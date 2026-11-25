#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "esp_wifi.h"

#include "csi2pcd_proto.h"

#ifndef CSI2PCD_SAT_ID
#error "CSI2PCD_SAT_ID must be defined (1, 2, or 3)"
#endif

static const char *TAG = "sat_node";

typedef enum {
    SAT_EVT_PING = 1,
    SAT_EVT_POLL_BURST = 2,
    SAT_EVT_CMD_SWITCH = 3,
    SAT_EVT_CMD_STOP = 4,
} sat_evt_type_t;

typedef struct {
    sat_evt_type_t type;
    int8_t rx_rssi;
    union {
        csi2pcd_rf_ping_t ping;
        csi2pcd_rf_poll_burst_t poll;
        csi2pcd_rf_cmd_switch_t sw;
        csi2pcd_rf_cmd_stop_t stop;
    } data;
} sat_ctrl_evt_t;

static uint8_t s_sink_mac[6];
static uint8_t s_my_mac[6];

static QueueHandle_t s_ctrl_queue;
static SemaphoreHandle_t s_ack_tx_sem;
static TaskHandle_t s_tx_task_handle;
static esp_timer_handle_t s_burst_timer;

static portMUX_TYPE s_state_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint8_t s_current_channel = CSI2PCD_HOME_CHANNEL;
static volatile int64_t s_last_sink_rx_us = 0;

static uint16_t s_burst_acq_id = 0;
static uint8_t s_burst_sender_turn = 0;
static uint8_t s_burst_channel = CSI2PCD_HOME_CHANNEL;
static uint32_t s_burst_seq = 0;
static uint16_t s_burst_remaining = 0;
static uint32_t s_burst_interval_us = 10000u;

static void stop_burst_unlocked(void)
{
    portENTER_CRITICAL(&s_state_mux);
    s_burst_remaining = 0;
    portEXIT_CRITICAL(&s_state_mux);
    esp_timer_stop(s_burst_timer);
}

static void IRAM_ATTR burst_timer_cb(void *arg)
{
    (void)arg;
    bool active = false;
    portENTER_CRITICAL(&s_state_mux);
    active = (s_burst_remaining > 0);
    portEXIT_CRITICAL(&s_state_mux);
    if (active && s_tx_task_handle != NULL) {
        xTaskNotifyGive(s_tx_task_handle);
    }
}

static void sat_tx_task(void *arg)
{
    (void)arg;
    csi2pcd_rf_csi_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.hdr.magic = CSI2PCD_RF_MAGIC;
    frame.hdr.version = CSI2PCD_PROTO_VERSION;
    frame.hdr.type = RF_PKT_CSI_FRAME;
    frame.hdr.sat_id = (uint8_t)CSI2PCD_SAT_ID;

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        bool send_now = false;
        bool last_frame = false;
        uint16_t acq_id = 0;
        uint8_t turn = 0;
        uint8_t ch = CSI2PCD_HOME_CHANNEL;
        uint32_t seq = 0;

        portENTER_CRITICAL(&s_state_mux);
        if (s_burst_remaining > 0) {
            acq_id = s_burst_acq_id;
            turn = s_burst_sender_turn;
            ch = s_burst_channel;
            seq = s_burst_seq++;
            s_burst_remaining--;
            send_now = true;
            last_frame = (s_burst_remaining == 0);
        }
        portEXIT_CRITICAL(&s_state_mux);

        if (!send_now) {
            esp_timer_stop(s_burst_timer);
            continue;
        }
        if (last_frame) {
            esp_timer_stop(s_burst_timer);
        }

        frame.hdr.sender_turn = turn;
        frame.acq_id = acq_id;
        frame.seq_num = seq;
        frame.channel = ch;

        esp_err_t err = esp_now_send(CSI2PCD_BCAST_MAC, (const uint8_t *)&frame, sizeof(frame));
        if (err == ESP_ERR_ESPNOW_NO_MEM) {
            vTaskDelay(pdMS_TO_TICKS(1));
            err = esp_now_send(CSI2PCD_BCAST_MAC, (const uint8_t *)&frame, sizeof(frame));
        }
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "esp_now_send CSI frame failed: %s", esp_err_to_name(err));
        }
    }
}

static void espnow_send_cb(const esp_now_send_info_t *tx_info, esp_now_send_status_t status)
{
    (void)tx_info;
    (void)status;
    if (s_ack_tx_sem != NULL) {
        xSemaphoreGive(s_ack_tx_sem);
    }
}

static void espnow_recv_cb(const esp_now_recv_info_t *esp_now_info, const uint8_t *data, int data_len)
{
    if (!esp_now_info || !esp_now_info->src_addr || !data || data_len < (int)sizeof(csi2pcd_rf_hdr_t)) {
        return;
    }

    if (memcmp(esp_now_info->src_addr, s_sink_mac, 6) != 0) {
        return;
    }

    csi2pcd_rf_hdr_t hdr;
    memcpy(&hdr, data, sizeof(hdr));
    if (hdr.magic != CSI2PCD_RF_MAGIC || hdr.version != CSI2PCD_PROTO_VERSION) {
        return;
    }

    s_last_sink_rx_us = esp_timer_get_time();

    sat_ctrl_evt_t evt;
    memset(&evt, 0, sizeof(evt));
    evt.rx_rssi = esp_now_info->rx_ctrl ? esp_now_info->rx_ctrl->rssi : -127;

    switch (hdr.type) {
    case RF_PKT_PING:
        if (data_len >= (int)sizeof(csi2pcd_rf_ping_t) && hdr.sat_id == CSI2PCD_SAT_ID) {
            evt.type = SAT_EVT_PING;
            memcpy(&evt.data.ping, data, sizeof(evt.data.ping));
            xQueueSend(s_ctrl_queue, &evt, 0);
        }
        break;

    case RF_PKT_POLL_BURST:
        if (data_len >= (int)sizeof(csi2pcd_rf_poll_burst_t)) {
            evt.type = SAT_EVT_POLL_BURST;
            memcpy(&evt.data.poll, data, sizeof(evt.data.poll));
            xQueueSend(s_ctrl_queue, &evt, 0);
        }
        break;

    case RF_PKT_CMD_SWITCH:
        if (data_len >= (int)sizeof(csi2pcd_rf_cmd_switch_t) && hdr.sat_id == CSI2PCD_SAT_ID) {
            evt.type = SAT_EVT_CMD_SWITCH;
            memcpy(&evt.data.sw, data, sizeof(evt.data.sw));
            xQueueSend(s_ctrl_queue, &evt, 0);
        }
        break;

    case RF_PKT_CMD_STOP:
        if (data_len >= (int)sizeof(csi2pcd_rf_cmd_stop_t)) {
            evt.type = SAT_EVT_CMD_STOP;
            memcpy(&evt.data.stop, data, sizeof(evt.data.stop));
            xQueueSend(s_ctrl_queue, &evt, 0);
        }
        break;

    default:
        break;
    }
}

static void sat_ctrl_task(void *arg)
{
    (void)arg;
    sat_ctrl_evt_t evt;

    for (;;) {
        if (xQueueReceive(s_ctrl_queue, &evt, pdMS_TO_TICKS(25)) == pdTRUE) {
            switch (evt.type) {
            case SAT_EVT_PING: {
                csi2pcd_rf_pong_t pong = {
                    .hdr = {
                        .magic = CSI2PCD_RF_MAGIC,
                        .version = CSI2PCD_PROTO_VERSION,
                        .type = RF_PKT_PONG,
                        .sat_id = (uint8_t)CSI2PCD_SAT_ID,
                        .sender_turn = 0,
                    },
                    .token = evt.data.ping.token,
                    .uptime_ms = (uint32_t)(esp_timer_get_time() / 1000LL),
                    .last_rssi = evt.rx_rssi,
                    .current_ch = s_current_channel,
                };
                esp_now_send(CSI2PCD_BCAST_MAC, (const uint8_t *)&pong, sizeof(pong));
                break;
            }

            case SAT_EVT_POLL_BURST: {
                if (evt.data.poll.hdr.sat_id != CSI2PCD_SAT_ID) {
                    stop_burst_unlocked();
                    break;
                }
                if (evt.data.poll.channel != 0 && evt.data.poll.channel != s_current_channel) {
                    stop_burst_unlocked();
                    csi2pcd_set_channel_ht40(evt.data.poll.channel);
                    s_current_channel = evt.data.poll.channel;
                }

                esp_timer_stop(s_burst_timer);
                uint32_t interval_us = evt.data.poll.interval_us ? evt.data.poll.interval_us : 10000u;
                uint16_t count = evt.data.poll.burst_count;

                portENTER_CRITICAL(&s_state_mux);
                s_burst_acq_id = evt.data.poll.acq_id;
                s_burst_sender_turn = evt.data.poll.hdr.sender_turn;
                s_burst_channel = s_current_channel;
                s_burst_seq = evt.data.poll.base_seq_num;
                s_burst_remaining = count;
                s_burst_interval_us = interval_us;
                portEXIT_CRITICAL(&s_state_mux);

                if (count > 0) {
                    xTaskNotifyGive(s_tx_task_handle);
                    if (count > 1) {
                        esp_timer_start_periodic(s_burst_timer, interval_us);
                    }
                }
                break;
            }

            case SAT_EVT_CMD_SWITCH: {
                stop_burst_unlocked();
                uint8_t next_ch = evt.data.sw.next_channel;

                csi2pcd_rf_ack_switch_t ack = {
                    .hdr = {
                        .magic = CSI2PCD_RF_MAGIC,
                        .version = CSI2PCD_PROTO_VERSION,
                        .type = RF_PKT_ACK_SWITCH,
                        .sat_id = (uint8_t)CSI2PCD_SAT_ID,
                        .sender_turn = evt.data.sw.hdr.sender_turn,
                    },
                    .next_channel = next_ch,
                    .reserved = 0,
                    .switch_token = evt.data.sw.switch_token,
                };

                xSemaphoreTake(s_ack_tx_sem, 0);
                if (esp_now_send(CSI2PCD_BCAST_MAC, (const uint8_t *)&ack, sizeof(ack)) == ESP_OK) {
                    xSemaphoreTake(s_ack_tx_sem, pdMS_TO_TICKS(5));
                }

                if (next_ch != s_current_channel) {
                    esp_err_t err = csi2pcd_set_channel_ht40(next_ch);
                    if (err == ESP_OK) {
                        s_current_channel = next_ch;
                    } else {
                        ESP_LOGE(TAG, "Failed channel switch to %u: %s", next_ch, esp_err_to_name(err));
                    }
                }
                s_last_sink_rx_us = esp_timer_get_time();
                break;
            }

            case SAT_EVT_CMD_STOP:
                stop_burst_unlocked();
                if (s_current_channel != CSI2PCD_HOME_CHANNEL) {
                    csi2pcd_set_channel_ht40(CSI2PCD_HOME_CHANNEL);
                    s_current_channel = CSI2PCD_HOME_CHANNEL;
                }
                break;
            }
        }

        /* 500 ms Home-Channel Watchdog */
        if (s_current_channel != CSI2PCD_HOME_CHANNEL) {
            int64_t silence_us = esp_timer_get_time() - s_last_sink_rx_us;
            if (silence_us >= (int64_t)CSI2PCD_SAT_WATCHDOG_US) {
                stop_burst_unlocked();
                csi2pcd_set_channel_ht40(CSI2PCD_HOME_CHANNEL);
                s_current_channel = CSI2PCD_HOME_CHANNEL;
                ESP_LOGW(TAG, "SAT_%d watchdog (%lld us silence) -> reverted to Ch %u",
                         CSI2PCD_SAT_ID, (long long)silence_us, CSI2PCD_HOME_CHANNEL);
            }
        }
    }
}

void app_main(void)
{
    csi2pcd_get_node_mac(0, s_sink_mac);
    csi2pcd_get_node_mac((uint8_t)CSI2PCD_SAT_ID, s_my_mac);

    ESP_ERROR_CHECK(csi2pcd_wifi_espnow_init((uint8_t)CSI2PCD_SAT_ID));

    s_ctrl_queue = xQueueCreate(16, sizeof(sat_ctrl_evt_t));
    s_ack_tx_sem = xSemaphoreCreateBinary();
    assert(s_ctrl_queue != NULL && s_ack_tx_sem != NULL);

    esp_timer_create_args_t timer_args = {
        .callback = burst_timer_cb,
        .name = "sat_burst",
        .dispatch_method = ESP_TIMER_TASK,
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &s_burst_timer));

    s_last_sink_rx_us = esp_timer_get_time();

    xTaskCreate(sat_tx_task, "sat_tx", 4096, NULL, 18, &s_tx_task_handle);
    xTaskCreate(sat_ctrl_task, "sat_ctrl", 4096, NULL, 19, NULL);

    ESP_ERROR_CHECK(esp_now_register_send_cb(espnow_send_cb));
    ESP_ERROR_CHECK(esp_now_register_recv_cb(espnow_recv_cb));

    ESP_LOGI(TAG, "SAT_%d ready | MAC=" MACSTR " | Home Ch=%u | Band=5GHz HT40",
             CSI2PCD_SAT_ID, MAC2STR(s_my_mac), CSI2PCD_HOME_CHANNEL);
}
