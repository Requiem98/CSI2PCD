#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/ringbuf.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/usb_serial_jtag.h"
#include "esp_csi_gain_ctrl.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_now.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "esp_wifi.h"

#include "csi2pcd_proto.h"

#define SINK_UART_NUM         UART_NUM_0
#define SINK_UART_BAUD        921600
#define SINK_CSI_RINGBUF_SIZE 65536u

typedef enum {
    SERIAL_PORT_UART0 = 0,
    SERIAL_PORT_USB_JTAG = 1,
} serial_port_id_t;

typedef enum {
    PARSE_SYNC0 = 0,
    PARSE_SYNC1,
    PARSE_TYPE,
    PARSE_LEN_LO,
    PARSE_LEN_HI,
    PARSE_BODY,
} parser_state_t;

typedef struct {
    parser_state_t state;
    uint8_t msg_type;
    uint16_t payload_len;
    uint16_t pos;
    uint8_t buf[3 + CSI2PCD_SERIAL_MAX_PAYLOAD + 2]; /* [type, len_lo, len_hi, payload..., crc_lo, crc_hi] */
} serial_parser_t;

typedef struct {
    uint8_t msg_type;
    uint16_t len;
    uint8_t payload[64];
} host_cmd_t;

static uint8_t s_sink_mac[6];

static SemaphoreHandle_t s_serial_tx_mux;
static volatile serial_port_id_t s_active_port = SERIAL_PORT_UART0;

static RingbufHandle_t s_csi_ringbuf;
static QueueHandle_t s_cmd_queue;
static SemaphoreHandle_t s_ack_sem;

static portMUX_TYPE s_acq_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool s_acq_active = false;
static volatile bool s_abort_requested = false;
static volatile uint16_t s_current_acq_id = 0;
static volatile uint8_t s_active_sat_id = 0;
static volatile uint8_t s_active_turn = 0;
static volatile uint8_t s_active_block_idx = 0;
static int64_t s_acq_start_us = 0;
static volatile int64_t s_last_csi_rx_us = 0;

static bool s_ts_init = false;
static uint32_t s_ts_last32 = 0;
static uint64_t s_ts_high = 0;

static uint32_t s_total_frames = 0;
static uint32_t s_block_counts[CSI2PCD_NUM_SATS][CSI2PCD_NUM_BLOCKS];
static volatile uint32_t s_ringbuf_drops = 0;

static volatile bool s_ping_active = false;
static volatile uint32_t s_ping_token = 0;
static volatile uint8_t s_ping_mask = 0;
static volatile int8_t s_ping_rssi[CSI2PCD_NUM_SATS];
static volatile uint32_t s_ping_uptime_ms[CSI2PCD_NUM_SATS];

static volatile bool s_wait_ack_active = false;
static volatile uint8_t s_wait_ack_sat_id = 0;
static volatile uint8_t s_wait_ack_next_ch = 0;
static volatile uint16_t s_wait_ack_token = 0;
static volatile bool s_wait_ack_received = false;

static uint16_t s_switch_token_counter = 0;
static uint8_t s_current_ch = CSI2PCD_HOME_CHANNEL;

static void write_port_bytes(serial_port_id_t port, const uint8_t *data, size_t len)
{
    if (port == SERIAL_PORT_UART0) {
        uart_write_bytes(SINK_UART_NUM, data, len);
    } else {
        size_t sent = 0;
        while (sent < len) {
            int n = usb_serial_jtag_write_bytes(data + sent, len - sent, pdMS_TO_TICKS(10));
            if (n <= 0) {
                break;
            }
            sent += (size_t)n;
        }
    }
}

static void serial_send_frame(uint8_t msg_type, const void *payload, uint16_t len)
{
    if (len > CSI2PCD_SERIAL_MAX_PAYLOAD) {
        return;
    }

    uint8_t hdr[5] = {
        CSI2PCD_SERIAL_SYNC0,
        CSI2PCD_SERIAL_SYNC1,
        msg_type,
        (uint8_t)(len & 0xFFu),
        (uint8_t)((len >> 8) & 0xFFu),
    };

    /* Compute CRC over [msg_type, len_lo, len_hi, payload...] */
    uint8_t crc_buf[3 + CSI2PCD_SERIAL_MAX_PAYLOAD];
    crc_buf[0] = hdr[2];
    crc_buf[1] = hdr[3];
    crc_buf[2] = hdr[4];
    if (len > 0 && payload != NULL) {
        memcpy(crc_buf + 3, payload, len);
    }
    uint16_t crc = csi2pcd_crc16_ccitt(crc_buf, 3u + len);
    uint8_t crc_bytes[2] = {
        (uint8_t)(crc & 0xFFu),
        (uint8_t)((crc >> 8) & 0xFFu),
    };

    xSemaphoreTake(s_serial_tx_mux, portMAX_DELAY);
    serial_port_id_t port = s_active_port;
    write_port_bytes(port, hdr, sizeof(hdr));
    if (len > 0 && payload != NULL) {
        write_port_bytes(port, (const uint8_t *)payload, len);
    }
    write_port_bytes(port, crc_bytes, sizeof(crc_bytes));
    xSemaphoreGive(s_serial_tx_mux);
}

static void serial_send_status(uint8_t level, const char *text)
{
    if (!text) {
        return;
    }
    size_t slen = strlen(text);
    if (slen > 200) {
        slen = 200;
    }
    uint8_t buf[1 + 200];
    buf[0] = level;
    memcpy(buf + 1, text, slen);
    serial_send_frame(SERIAL_MSG_STATUS, buf, (uint16_t)(1u + slen));
}

static void dispatch_host_frame(serial_port_id_t port, const serial_parser_t *p)
{
    s_active_port = port;

    if (p->msg_type == SERIAL_CMD_ABORT) {
        s_abort_requested = true;
    }

    host_cmd_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.msg_type = p->msg_type;
    cmd.len = p->payload_len <= sizeof(cmd.payload) ? p->payload_len : (uint16_t)sizeof(cmd.payload);
    if (cmd.len > 0) {
        memcpy(cmd.payload, p->buf + 3, cmd.len);
    }
    xQueueSend(s_cmd_queue, &cmd, 0);
}

static void parser_feed_byte(serial_parser_t *p, serial_port_id_t port, uint8_t b)
{
    switch (p->state) {
    case PARSE_SYNC0:
        if (b == CSI2PCD_SERIAL_SYNC0) {
            p->state = PARSE_SYNC1;
        }
        break;
    case PARSE_SYNC1:
        if (b == CSI2PCD_SERIAL_SYNC1) {
            p->state = PARSE_TYPE;
        } else if (b != CSI2PCD_SERIAL_SYNC0) {
            p->state = PARSE_SYNC0;
        }
        break;
    case PARSE_TYPE:
        p->msg_type = b;
        p->buf[0] = b;
        p->state = PARSE_LEN_LO;
        break;
    case PARSE_LEN_LO:
        p->payload_len = b;
        p->buf[1] = b;
        p->state = PARSE_LEN_HI;
        break;
    case PARSE_LEN_HI:
        p->payload_len |= ((uint16_t)b << 8);
        p->buf[2] = b;
        if (p->payload_len > CSI2PCD_SERIAL_MAX_PAYLOAD) {
            p->state = PARSE_SYNC0;
        } else {
            p->pos = 0;
            p->state = PARSE_BODY;
        }
        break;
    case PARSE_BODY: {
        uint16_t target = (uint16_t)(p->payload_len + 2u);
        p->buf[3u + p->pos] = b;
        p->pos++;
        if (p->pos >= target) {
            uint16_t expected_crc = (uint16_t)p->buf[3u + p->payload_len] |
                                    ((uint16_t)p->buf[3u + p->payload_len + 1u] << 8);
            uint16_t actual_crc = csi2pcd_crc16_ccitt(p->buf, 3u + p->payload_len);
            if (expected_crc == actual_crc) {
                dispatch_host_frame(port, p);
            }
            p->state = PARSE_SYNC0;
        }
        break;
    }
    }
}

static void serial_rx_task(void *arg)
{
    (void)arg;
    static serial_parser_t uart_parser = {0};
    static serial_parser_t jtag_parser = {0};
    uint8_t rx_buf[128];

    for (;;) {
        bool any = false;

        int n_uart = uart_read_bytes(SINK_UART_NUM, rx_buf, sizeof(rx_buf), 0);
        if (n_uart > 0) {
            any = true;
            for (int i = 0; i < n_uart; ++i) {
                parser_feed_byte(&uart_parser, SERIAL_PORT_UART0, rx_buf[i]);
            }
        }

        int n_jtag = usb_serial_jtag_read_bytes(rx_buf, sizeof(rx_buf), 0);
        if (n_jtag > 0) {
            any = true;
            for (int i = 0; i < n_jtag; ++i) {
                parser_feed_byte(&jtag_parser, SERIAL_PORT_USB_JTAG, rx_buf[i]);
            }
        }

        if (!any) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
}

static void serial_tx_task(void *arg)
{
    (void)arg;
    for (;;) {
        size_t item_size = 0;
        void *item = xRingbufferReceive(s_csi_ringbuf, &item_size, pdMS_TO_TICKS(20));
        if (item != NULL) {
            serial_send_frame(SERIAL_MSG_CSI_RECORD, item, (uint16_t)item_size);
            vRingbufferReturnItem(s_csi_ringbuf, item);
        }
    }
}

static void espnow_recv_cb(const esp_now_recv_info_t *esp_now_info, const uint8_t *data, int data_len)
{
    if (!esp_now_info || !esp_now_info->src_addr || !data || data_len < (int)sizeof(csi2pcd_rf_hdr_t)) {
        return;
    }

    const uint8_t *src = esp_now_info->src_addr;
    if (src[0] != 0x1a || src[1] != 0x00 || src[2] != 0x00 || src[3] != 0x00 || src[4] != 0x00 ||
        src[5] < 1 || src[5] > CSI2PCD_NUM_SATS) {
        return;
    }

    csi2pcd_rf_hdr_t hdr;
    memcpy(&hdr, data, sizeof(hdr));
    if (hdr.magic != CSI2PCD_RF_MAGIC || hdr.version != CSI2PCD_PROTO_VERSION || hdr.sat_id != src[5]) {
        return;
    }

    if (hdr.type == RF_PKT_PONG && data_len >= (int)sizeof(csi2pcd_rf_pong_t)) {
        csi2pcd_rf_pong_t pong;
        memcpy(&pong, data, sizeof(pong));
        if (s_ping_active && pong.token == s_ping_token) {
            uint8_t idx = (uint8_t)(pong.hdr.sat_id - 1u);
            s_ping_rssi[idx] = esp_now_info->rx_ctrl ? esp_now_info->rx_ctrl->rssi : pong.last_rssi;
            s_ping_uptime_ms[idx] = pong.uptime_ms;
            s_ping_mask |= (uint8_t)(1u << idx);
        }
    } else if (hdr.type == RF_PKT_ACK_SWITCH && data_len >= (int)sizeof(csi2pcd_rf_ack_switch_t)) {
        csi2pcd_rf_ack_switch_t ack;
        memcpy(&ack, data, sizeof(ack));
        if (s_wait_ack_active &&
            ack.hdr.sat_id == s_wait_ack_sat_id &&
            ack.next_channel == s_wait_ack_next_ch &&
            ack.switch_token == s_wait_ack_token) {
            s_wait_ack_received = true;
            xSemaphoreGive(s_ack_sem);
        }
    }
}

static void wifi_csi_rx_cb(void *ctx, wifi_csi_info_t *info)
{
    (void)ctx;
    if (!info || !info->buf || !info->payload || info->len == 0 || info->len > CSI2PCD_MAX_CSI_BYTES) {
        return;
    }

    bool active;
    uint8_t active_sat;
    uint8_t active_turn;
    uint8_t active_block;
    uint16_t acq_id;
    int64_t t_acq_start;

    portENTER_CRITICAL(&s_acq_mux);
    active = s_acq_active;
    active_sat = s_active_sat_id;
    active_turn = s_active_turn;
    active_block = s_active_block_idx;
    acq_id = s_current_acq_id;
    t_acq_start = s_acq_start_us;
    portEXIT_CRITICAL(&s_acq_mux);

    if (!active || active_sat < 1 || active_sat > CSI2PCD_NUM_SATS) {
        return;
    }

    if (info->mac[0] != 0x1a || info->mac[1] != 0x00 || info->mac[2] != 0x00 ||
        info->mac[3] != 0x00 || info->mac[4] != 0x00 || info->mac[5] != active_sat) {
        return;
    }

    csi2pcd_rf_csi_frame_t rf;
    if (!csi2pcd_extract_csi_frame_from_mpdu(info->payload, info->payload_len, &rf)) {
        return;
    }
    if (rf.acq_id != acq_id || rf.hdr.sat_id != active_sat) {
        return;
    }

    const wifi_pkt_rx_ctrl_t *rx_ctrl = &info->rx_ctrl;
    uint8_t agc_gain = 0;
    int8_t fft_gain = 0;
    esp_csi_gain_ctrl_get_rx_gain(rx_ctrl, &agc_gain, &fft_gain);

    int64_t now_us = esp_timer_get_time();
    uint64_t rel_us = (now_us > t_acq_start) ? (uint64_t)(now_us - t_acq_start) : 0ULL;

    portENTER_CRITICAL(&s_acq_mux);
    uint32_t ts32 = rx_ctrl->timestamp;
    if (!s_ts_init) {
        s_ts_init = true;
        s_ts_last32 = ts32;
        s_ts_high = 0;
    } else if (ts32 < s_ts_last32 && (s_ts_last32 - ts32) > 0x80000000u) {
        s_ts_high += (1ULL << 32);
    }
    s_ts_last32 = ts32;
    uint64_t hw_ts_us = s_ts_high | (uint64_t)ts32;

    s_last_csi_rx_us = now_us;
    s_total_frames++;
    if (active_block < CSI2PCD_NUM_BLOCKS) {
        s_block_counts[active_sat - 1u][active_block]++;
    }
    portEXIT_CRITICAL(&s_acq_mux);

    size_t total_len = sizeof(csi2pcd_serial_csi_hdr_t) + (size_t)info->len;
    void *item = NULL;
    if (xRingbufferSendAcquire(s_csi_ringbuf, &item, total_len, 0) != pdTRUE || item == NULL) {
        s_ringbuf_drops++;
        return;
    }

    csi2pcd_serial_csi_hdr_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.acq_id = acq_id;
    rec.acq_rel_us = rel_us;
    rec.hw_timestamp_us = hw_ts_us;
    rec.sender_turn = active_turn;
    rec.tx_sat_id = active_sat;
    memcpy(rec.tx_mac, info->mac, 6);
    rec.seq_num = rf.seq_num;
    rec.channel = (uint8_t)rx_ctrl->channel;
    rec.secondary_channel = (uint8_t)rx_ctrl->second;
    rec.cur_bb_format = (uint8_t)rx_ctrl->cur_bb_format;
    rec.he_siga1 = rx_ctrl->he_siga1;
    rec.he_siga2 = rx_ctrl->he_siga2;
    rec.rssi = rx_ctrl->rssi;
    rec.noise_floor = rx_ctrl->noise_floor;
    rec.agc_gain = agc_gain;
    rec.fft_gain = fft_gain;
    rec.rx_state = (uint8_t)rx_ctrl->rx_state;
    rec.first_word_invalid = info->first_word_invalid ? 1u : 0u;
    rec.csi_len = info->len;

    memcpy(item, &rec, sizeof(rec));
    memcpy((uint8_t *)item + sizeof(rec), info->buf, info->len);
    xRingbufferSendComplete(s_csi_ringbuf, item);
}

static void wifi_csi_init(void)
{
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));

    wifi_csi_config_t csi_config = {
        .enable                   = 1,
        .acquire_csi_legacy       = 0,
        .acquire_csi_force_lltf   = 0,
        .acquire_csi_ht20         = 1,
        .acquire_csi_ht40         = 1,
        .acquire_csi_vht          = 0,
        .acquire_csi_su           = 0,
        .acquire_csi_mu           = 0,
        .acquire_csi_dcm          = 0,
        .acquire_csi_beamformed   = 0,
        .acquire_csi_he_stbc_mode = 2,
        .val_scale_cfg            = 0,
        .dump_ack_en              = 0,
        .lltf_bit_mode            = 0,
        .reserved                 = 0,
    };
    ESP_ERROR_CHECK(esp_wifi_set_csi_config(&csi_config));
    ESP_ERROR_CHECK(esp_wifi_set_csi_rx_cb(wifi_csi_rx_cb, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_csi(true));
}

static void broadcast_stop(uint16_t acq_id)
{
    csi2pcd_rf_cmd_stop_t stop_pkt = {
        .hdr = {
            .magic = CSI2PCD_RF_MAGIC,
            .version = CSI2PCD_PROTO_VERSION,
            .type = RF_PKT_CMD_STOP,
            .sat_id = 0,
            .sender_turn = 0,
        },
        .acq_id = acq_id,
    };
    esp_now_send(CSI2PCD_BCAST_MAC, (const uint8_t *)&stop_pkt, sizeof(stop_pkt));
}

static void handle_ping_cmd(const csi2pcd_serial_cmd_ping_t *ping_cmd)
{
    if (s_current_ch != CSI2PCD_HOME_CHANNEL) {
        csi2pcd_set_channel_ht40(CSI2PCD_HOME_CHANNEL);
        s_current_ch = CSI2PCD_HOME_CHANNEL;
    }

    s_ping_token = ping_cmd->token;
    s_ping_mask = 0;
    for (int i = 0; i < CSI2PCD_NUM_SATS; ++i) {
        s_ping_rssi[i] = -127;
        s_ping_uptime_ms[i] = 0;
    }
    s_ping_active = true;

    for (int attempt = 0; attempt < 3 && s_ping_mask != 0x07u; ++attempt) {
        for (uint8_t sat = 1; sat <= CSI2PCD_NUM_SATS; ++sat) {
            if (s_ping_mask & (1u << (sat - 1u))) {
                continue;
            }
            csi2pcd_rf_ping_t pkt = {
                .hdr = {
                    .magic = CSI2PCD_RF_MAGIC,
                    .version = CSI2PCD_PROTO_VERSION,
                    .type = RF_PKT_PING,
                    .sat_id = sat,
                    .sender_turn = 0,
                },
                .token = ping_cmd->token,
            };
            esp_now_send(CSI2PCD_BCAST_MAC, (const uint8_t *)&pkt, sizeof(pkt));
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        vTaskDelay(pdMS_TO_TICKS(12));
    }

    s_ping_active = false;

    csi2pcd_serial_pong_report_t rep = {
        .token = ping_cmd->token,
        .reachable_mask = s_ping_mask,
    };
    for (int i = 0; i < CSI2PCD_NUM_SATS; ++i) {
        rep.sat_rssi[i] = s_ping_rssi[i];
        rep.sat_uptime_ms[i] = s_ping_uptime_ms[i];
    }
    serial_send_frame(SERIAL_MSG_PONG_REPORT, &rep, sizeof(rep));
}

static void perform_channel_switch(uint8_t sat_id, uint8_t turn, uint8_t next_ch,
                                   bool *out_ack, uint8_t *out_retries)
{
    bool got_ack = false;
    uint8_t retries_used = 0;

    for (uint8_t attempt = 0; attempt < CSI2PCD_SWITCH_MAX_RETRIES; ++attempt) {
        uint16_t token = ++s_switch_token_counter;
        s_wait_ack_sat_id = sat_id;
        s_wait_ack_next_ch = next_ch;
        s_wait_ack_token = token;
        s_wait_ack_received = false;
        xSemaphoreTake(s_ack_sem, 0);
        s_wait_ack_active = true;

        csi2pcd_rf_cmd_switch_t sw = {
            .hdr = {
                .magic = CSI2PCD_RF_MAGIC,
                .version = CSI2PCD_PROTO_VERSION,
                .type = RF_PKT_CMD_SWITCH,
                .sat_id = sat_id,
                .sender_turn = turn,
            },
            .next_channel = next_ch,
            .reserved = 0,
            .switch_token = token,
        };
        esp_now_send(CSI2PCD_BCAST_MAC, (const uint8_t *)&sw, sizeof(sw));

        if (xSemaphoreTake(s_ack_sem, pdMS_TO_TICKS(CSI2PCD_SWITCH_ACK_TIMEOUT_MS)) == pdTRUE &&
            s_wait_ack_received) {
            got_ack = true;
            retries_used = attempt;
            break;
        }
        retries_used = (uint8_t)(attempt + 1u);
    }

    s_wait_ack_active = false;
    csi2pcd_set_channel_ht40(next_ch);
    s_current_ch = next_ch;

    if (out_ack) {
        *out_ack = got_ack;
    }
    if (out_retries) {
        *out_retries = retries_used;
    }
}

static void wait_until_us(int64_t target_us)
{
    while (!s_abort_requested) {
        int64_t rem = target_us - esp_timer_get_time();
        if (rem <= 0) {
            break;
        }
        if (rem > 10000LL) {
            vTaskDelay(pdMS_TO_TICKS((uint32_t)(rem / 1000LL)));
        } else if (rem > 1000LL) {
            vTaskDelay(1);
        } else {
            esp_rom_delay_us((uint32_t)rem);
            break;
        }
    }
}

static void handle_start_acq_cmd(const csi2pcd_serial_cmd_start_acq_t *cfg)
{
    uint32_t block_ms = cfg->block_duration_ms ? cfg->block_duration_ms : CSI2PCD_DEFAULT_BLOCK_MS;
    uint16_t rate_hz = cfg->rate_hz ? cfg->rate_hz : CSI2PCD_DEFAULT_RATE_HZ;
    uint32_t interval_us = 1000000u / (uint32_t)rate_hz;
    int64_t block_duration_us = (int64_t)block_ms * 1000LL;

    s_abort_requested = false;
    if (s_current_ch != CSI2PCD_HOME_CHANNEL) {
        csi2pcd_set_channel_ht40(CSI2PCD_HOME_CHANNEL);
        s_current_ch = CSI2PCD_HOME_CHANNEL;
    }
    broadcast_stop(cfg->acq_id);
    vTaskDelay(pdMS_TO_TICKS(5));

    /* Drain any leftover CSI items from previous run */
    for (;;) {
        size_t sz = 0;
        void *old = xRingbufferReceive(s_csi_ringbuf, &sz, 0);
        if (!old) {
            break;
        }
        vRingbufferReturnItem(s_csi_ringbuf, old);
    }

    int64_t t_acq_start = esp_timer_get_time();
    portENTER_CRITICAL(&s_acq_mux);
    s_current_acq_id = cfg->acq_id;
    s_active_sat_id = 1;
    s_active_turn = 1;
    s_active_block_idx = 0;
    s_acq_start_us = t_acq_start;
    s_last_csi_rx_us = t_acq_start;
    s_ts_init = false;
    s_ts_last32 = 0;
    s_ts_high = 0;
    s_total_frames = 0;
    memset(s_block_counts, 0, sizeof(s_block_counts));
    s_ringbuf_drops = 0;
    s_acq_active = true;
    portEXIT_CRITICAL(&s_acq_mux);

    csi2pcd_serial_acq_started_t started = {
        .acq_id = cfg->acq_id,
        .rx_corner = cfg->rx_corner,
        .block_duration_ms = block_ms,
        .rate_hz = rate_hz,
    };
    memcpy(started.sink_mac, s_sink_mac, 6);
    serial_send_frame(SERIAL_MSG_ACQ_STARTED, &started, sizeof(started));

    uint32_t switch_retries_total = 0;
    uint32_t rescues_count = 0;
    uint32_t seq_counters[CSI2PCD_NUM_SATS] = {0, 0, 0};

    for (uint8_t turn_idx = 0; turn_idx < CSI2PCD_NUM_SATS && !s_abort_requested; ++turn_idx) {
        uint8_t active_sat = (uint8_t)(turn_idx + 1u);
        uint8_t sender_turn = (uint8_t)(turn_idx + 1u);

        for (uint8_t block_idx = 0; block_idx < CSI2PCD_NUM_BLOCKS && !s_abort_requested; ++block_idx) {
            uint8_t block_ch = CSI2PCD_CHANNEL_SEQ[block_idx];
            if (s_current_ch != block_ch) {
                csi2pcd_set_channel_ht40(block_ch);
                s_current_ch = block_ch;
            }

            int64_t t_block_start = t_acq_start + (int64_t)(turn_idx * CSI2PCD_NUM_BLOCKS + block_idx) * block_duration_us;
            int64_t t_block_end = t_block_start + block_duration_us;
            int64_t t_switch_deadline = t_block_end - (int64_t)CSI2PCD_SWITCH_GUARD_US;

            portENTER_CRITICAL(&s_acq_mux);
            s_active_sat_id = active_sat;
            s_active_turn = sender_turn;
            s_active_block_idx = block_idx;
            s_last_csi_rx_us = esp_timer_get_time();
            portEXIT_CRITICAL(&s_acq_mux);

            int64_t next_poll_us = esp_timer_get_time();

            while (!s_abort_requested) {
                int64_t now = esp_timer_get_time();
                if (now >= t_switch_deadline) {
                    break;
                }

                /* Active rescue if silent > 600 ms on secondary channel */
                int64_t last_csi = s_last_csi_rx_us;
                if (s_current_ch != CSI2PCD_HOME_CHANNEL &&
                    (now - last_csi) >= (int64_t)CSI2PCD_SINK_RESCUE_SILENCE_US &&
                    (t_switch_deadline - now) >= 700000LL) {
                    csi2pcd_set_channel_ht40(CSI2PCD_HOME_CHANNEL);
                    s_current_ch = CSI2PCD_HOME_CHANNEL;
                    vTaskDelay(pdMS_TO_TICKS(2));

                    bool rescue_ack = false;
                    uint8_t rescue_retries = 0;
                    perform_channel_switch(active_sat, sender_turn, block_ch, &rescue_ack, &rescue_retries);
                    switch_retries_total += rescue_retries;
                    rescues_count++;

                    portENTER_CRITICAL(&s_acq_mux);
                    s_last_csi_rx_us = esp_timer_get_time();
                    portEXIT_CRITICAL(&s_acq_mux);
                    next_poll_us = esp_timer_get_time();
                    serial_send_status(1, "Rescued satellite from Home Ch 36");
                    now = next_poll_us;
                }

                if (now >= next_poll_us) {
                    int64_t rem_us = t_switch_deadline - now;
                    uint32_t max_frames = (uint32_t)(rem_us / (int64_t)interval_us);
                    if (max_frames > CSI2PCD_BURST_COUNT) {
                        max_frames = CSI2PCD_BURST_COUNT;
                    }
                    if (max_frames > 0) {
                        csi2pcd_rf_poll_burst_t poll = {
                            .hdr = {
                                .magic = CSI2PCD_RF_MAGIC,
                                .version = CSI2PCD_PROTO_VERSION,
                                .type = RF_PKT_POLL_BURST,
                                .sat_id = active_sat,
                                .sender_turn = sender_turn,
                            },
                            .acq_id = cfg->acq_id,
                            .burst_count = (uint16_t)max_frames,
                            .interval_us = interval_us,
                            .base_seq_num = seq_counters[turn_idx],
                            .channel = block_ch,
                        };
                        esp_now_send(CSI2PCD_BCAST_MAC, (const uint8_t *)&poll, sizeof(poll));
                        seq_counters[turn_idx] += max_frames;
                    }
                    next_poll_us = now + (int64_t)CSI2PCD_POLL_PERIOD_US;
                }

                vTaskDelay(pdMS_TO_TICKS(10));
            }

            if (s_abort_requested) {
                break;
            }

            uint8_t next_ch = (block_idx + 1u < CSI2PCD_NUM_BLOCKS)
                                  ? CSI2PCD_CHANNEL_SEQ[block_idx + 1u]
                                  : CSI2PCD_HOME_CHANNEL;
            bool ack_ok = true;
            uint8_t retries = 0;
            if (s_current_ch != next_ch) {
                perform_channel_switch(active_sat, sender_turn, next_ch, &ack_ok, &retries);
                switch_retries_total += retries;
            }

            csi2pcd_serial_block_transition_t trans = {
                .acq_id = cfg->acq_id,
                .sender_turn = sender_turn,
                .block_idx = block_idx,
                .channel = block_ch,
                .ack_received = ack_ok ? 1u : 0u,
                .retries_used = retries,
            };
            serial_send_frame(SERIAL_MSG_BLOCK_TRANSITION, &trans, sizeof(trans));

            wait_until_us(t_block_end);
        }
    }

    portENTER_CRITICAL(&s_acq_mux);
    s_acq_active = false;
    portEXIT_CRITICAL(&s_acq_mux);

    if (s_current_ch != CSI2PCD_HOME_CHANNEL) {
        csi2pcd_set_channel_ht40(CSI2PCD_HOME_CHANNEL);
        s_current_ch = CSI2PCD_HOME_CHANNEL;
    }
    broadcast_stop(cfg->acq_id);

    /* Allow serial_tx_task to drain queued CSI records */
    vTaskDelay(pdMS_TO_TICKS(60));

    csi2pcd_serial_acq_done_t done;
    memset(&done, 0, sizeof(done));
    done.acq_id = cfg->acq_id;
    done.aborted = s_abort_requested ? 1u : 0u;
    portENTER_CRITICAL(&s_acq_mux);
    done.total_frames = s_total_frames;
    memcpy(done.block_counts, s_block_counts, sizeof(done.block_counts));
    done.ringbuf_drops = s_ringbuf_drops;
    portEXIT_CRITICAL(&s_acq_mux);
    done.switch_retries_total = switch_retries_total;
    done.rescues_count = rescues_count;

    serial_send_frame(SERIAL_MSG_ACQ_DONE, &done, sizeof(done));
    s_abort_requested = false;
}

static void acq_coord_task(void *arg)
{
    (void)arg;
    host_cmd_t cmd;
    for (;;) {
        if (xQueueReceive(s_cmd_queue, &cmd, portMAX_DELAY) == pdTRUE) {
            if (cmd.msg_type == SERIAL_CMD_PING && cmd.len >= sizeof(csi2pcd_serial_cmd_ping_t)) {
                csi2pcd_serial_cmd_ping_t ping;
                memcpy(&ping, cmd.payload, sizeof(ping));
                handle_ping_cmd(&ping);
            } else if (cmd.msg_type == SERIAL_CMD_START_ACQ &&
                       cmd.len >= sizeof(csi2pcd_serial_cmd_start_acq_t)) {
                csi2pcd_serial_cmd_start_acq_t acq;
                memcpy(&acq, cmd.payload, sizeof(acq));
                handle_start_acq_cmd(&acq);
            } else if (cmd.msg_type == SERIAL_CMD_ABORT) {
                s_abort_requested = false;
                broadcast_stop(0);
                serial_send_status(0, "Idle abort acknowledged");
            }
        }
    }
}

static void init_serial_ports(void)
{
    uart_config_t uart_cfg = {
        .baud_rate = SINK_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(SINK_UART_NUM, 2048, 8192, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(SINK_UART_NUM, &uart_cfg));

    usb_serial_jtag_driver_config_t jtag_cfg = {
        .tx_buffer_size = 8192,
        .rx_buffer_size = 1024,
    };
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&jtag_cfg));
}

void app_main(void)
{
    csi2pcd_get_node_mac(0, s_sink_mac);

    /* Suppress raw console logs so binary serial frames stay uncorrupted */
    esp_log_level_set("*", ESP_LOG_NONE);

    s_serial_tx_mux = xSemaphoreCreateMutex();
    s_ack_sem = xSemaphoreCreateBinary();
    s_cmd_queue = xQueueCreate(8, sizeof(host_cmd_t));
    s_csi_ringbuf = xRingbufferCreate(SINK_CSI_RINGBUF_SIZE, RINGBUF_TYPE_NOSPLIT);
    assert(s_serial_tx_mux && s_ack_sem && s_cmd_queue && s_csi_ringbuf);

    init_serial_ports();
    ESP_ERROR_CHECK(csi2pcd_wifi_espnow_init(0));
    ESP_ERROR_CHECK(esp_now_register_recv_cb(espnow_recv_cb));
    wifi_csi_init();

    xTaskCreate(serial_tx_task, "serial_tx", 4096, NULL, 15, NULL);
    xTaskCreate(serial_rx_task, "serial_rx", 4096, NULL, 16, NULL);
    xTaskCreate(acq_coord_task, "acq_coord", 6144, NULL, 17, NULL);
}
