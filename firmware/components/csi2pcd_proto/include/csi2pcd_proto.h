#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CSI2PCD_RF_MAGIC              0x32495343u  /* "CSI2" little-endian */
#define CSI2PCD_PROTO_VERSION         1u

#define CSI2PCD_HOME_CHANNEL          36u
#define CSI2PCD_NUM_SATS              3u
#define CSI2PCD_NUM_BLOCKS            4u

#define CSI2PCD_DEFAULT_BLOCK_MS      5000u
#define CSI2PCD_DEFAULT_RATE_HZ       100u

#define CSI2PCD_POLL_PERIOD_US        200000ULL
#define CSI2PCD_BURST_COUNT           20u
#define CSI2PCD_SWITCH_GUARD_US       25000ULL
#define CSI2PCD_SWITCH_ACK_TIMEOUT_MS 10u
#define CSI2PCD_SWITCH_MAX_RETRIES    5u
#define CSI2PCD_SAT_WATCHDOG_US       500000ULL
#define CSI2PCD_SINK_RESCUE_SILENCE_US 600000ULL

#define CSI2PCD_SERIAL_SYNC0          0xC5u
#define CSI2PCD_SERIAL_SYNC1          0x5Au
#define CSI2PCD_MAX_CSI_BYTES         640u
#define CSI2PCD_SERIAL_MAX_PAYLOAD    768u

extern const uint8_t CSI2PCD_CHANNEL_SEQ[CSI2PCD_NUM_BLOCKS];
extern const uint8_t CSI2PCD_BCAST_MAC[6];

typedef enum {
    RF_PKT_PING       = 0x01,
    RF_PKT_PONG       = 0x02,
    RF_PKT_POLL_BURST = 0x03,
    RF_PKT_CSI_FRAME  = 0x04,
    RF_PKT_CMD_SWITCH = 0x05,
    RF_PKT_ACK_SWITCH = 0x06,
    RF_PKT_CMD_STOP   = 0x07,
} csi2pcd_rf_pkt_type_t;

typedef enum {
    SERIAL_CMD_PING      = 0x01,
    SERIAL_CMD_START_ACQ = 0x02,
    SERIAL_CMD_ABORT     = 0x03,

    SERIAL_MSG_PONG_REPORT      = 0x81,
    SERIAL_MSG_ACQ_STARTED      = 0x82,
    SERIAL_MSG_CSI_RECORD       = 0x83,
    SERIAL_MSG_BLOCK_TRANSITION = 0x84,
    SERIAL_MSG_ACQ_DONE         = 0x85,
    SERIAL_MSG_STATUS           = 0x86,
} csi2pcd_serial_msg_type_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint8_t version;
    uint8_t type;
    uint8_t sat_id;
    uint8_t sender_turn;
} csi2pcd_rf_hdr_t;

typedef struct __attribute__((packed)) {
    csi2pcd_rf_hdr_t hdr;
    uint32_t token;
} csi2pcd_rf_ping_t;

typedef struct __attribute__((packed)) {
    csi2pcd_rf_hdr_t hdr;
    uint32_t token;
    uint32_t uptime_ms;
    int8_t last_rssi;
    uint8_t current_ch;
} csi2pcd_rf_pong_t;

typedef struct __attribute__((packed)) {
    csi2pcd_rf_hdr_t hdr;
    uint16_t acq_id;
    uint16_t burst_count;
    uint32_t interval_us;
    uint32_t base_seq_num;
    uint8_t channel;
} csi2pcd_rf_poll_burst_t;

typedef struct __attribute__((packed)) {
    csi2pcd_rf_hdr_t hdr;
    uint16_t acq_id;
    uint32_t seq_num;
    uint8_t channel;
    uint8_t pad[25];
} csi2pcd_rf_csi_frame_t;

typedef struct __attribute__((packed)) {
    csi2pcd_rf_hdr_t hdr;
    uint8_t next_channel;
    uint8_t reserved;
    uint16_t switch_token;
} csi2pcd_rf_cmd_switch_t;

typedef struct __attribute__((packed)) {
    csi2pcd_rf_hdr_t hdr;
    uint8_t next_channel;
    uint8_t reserved;
    uint16_t switch_token;
} csi2pcd_rf_ack_switch_t;

typedef struct __attribute__((packed)) {
    csi2pcd_rf_hdr_t hdr;
    uint16_t acq_id;
} csi2pcd_rf_cmd_stop_t;

typedef struct __attribute__((packed)) {
    uint32_t token;
} csi2pcd_serial_cmd_ping_t;

typedef struct __attribute__((packed)) {
    uint16_t acq_id;
    uint8_t rx_corner;
    uint8_t reserved;
    uint32_t block_duration_ms;
    uint16_t rate_hz;
} csi2pcd_serial_cmd_start_acq_t;

typedef struct __attribute__((packed)) {
    uint32_t token;
    uint8_t reachable_mask;
    int8_t sat_rssi[CSI2PCD_NUM_SATS];
    uint32_t sat_uptime_ms[CSI2PCD_NUM_SATS];
} csi2pcd_serial_pong_report_t;

typedef struct __attribute__((packed)) {
    uint16_t acq_id;
    uint8_t rx_corner;
    uint8_t sink_mac[6];
    uint32_t block_duration_ms;
    uint16_t rate_hz;
} csi2pcd_serial_acq_started_t;

typedef struct __attribute__((packed)) {
    uint16_t acq_id;
    uint64_t acq_rel_us;
    uint64_t hw_timestamp_us;
    uint8_t sender_turn;
    uint8_t tx_sat_id;
    uint8_t tx_mac[6];
    uint32_t seq_num;
    uint8_t channel;
    uint8_t secondary_channel;
    uint8_t cur_bb_format;
    uint32_t he_siga1;
    uint16_t he_siga2;
    int8_t rssi;
    int8_t noise_floor;
    uint8_t agc_gain;
    int8_t fft_gain;
    uint8_t rx_state;
    uint8_t first_word_invalid;
    uint16_t csi_len;
} csi2pcd_serial_csi_hdr_t;

typedef struct __attribute__((packed)) {
    uint16_t acq_id;
    uint8_t sender_turn;
    uint8_t block_idx;
    uint8_t channel;
    uint8_t ack_received;
    uint8_t retries_used;
} csi2pcd_serial_block_transition_t;

typedef struct __attribute__((packed)) {
    uint16_t acq_id;
    uint8_t aborted;
    uint32_t total_frames;
    uint32_t block_counts[CSI2PCD_NUM_SATS][CSI2PCD_NUM_BLOCKS];
    uint32_t ringbuf_drops;
    uint32_t switch_retries_total;
    uint32_t rescues_count;
} csi2pcd_serial_acq_done_t;

void csi2pcd_get_node_mac(uint8_t node_id, uint8_t out_mac[6]);
uint16_t csi2pcd_crc16_ccitt(const uint8_t *data, size_t len);
esp_err_t csi2pcd_wifi_espnow_init(uint8_t node_id);
esp_err_t csi2pcd_set_channel_ht40(uint8_t primary_ch);
bool csi2pcd_extract_csi_frame_from_mpdu(const uint8_t *payload, uint16_t payload_len,
                                         csi2pcd_rf_csi_frame_t *out_frame);

#ifdef __cplusplus
}
#endif
