#include "csi2pcd_proto.h"

#include <string.h>
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

const uint8_t CSI2PCD_CHANNEL_SEQ[CSI2PCD_NUM_BLOCKS] = {36, 44, 149, 157};
const uint8_t CSI2PCD_BCAST_MAC[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

void csi2pcd_get_node_mac(uint8_t node_id, uint8_t out_mac[6])
{
    out_mac[0] = 0x1a;
    out_mac[1] = 0x00;
    out_mac[2] = 0x00;
    out_mac[3] = 0x00;
    out_mac[4] = 0x00;
    out_mac[5] = node_id;
}

uint16_t csi2pcd_crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x8000u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

esp_err_t csi2pcd_set_channel_ht40(uint8_t primary_ch)
{
    esp_err_t err = esp_wifi_set_channel(primary_ch, WIFI_SECOND_CHAN_ABOVE);
    if (err != ESP_OK) {
        return err;
    }

    esp_now_rate_config_t rate_config = {
        .phymode = WIFI_PHY_MODE_HT40,
        .rate = WIFI_PHY_RATE_MCS0_LGI,
        .ersu = false,
        .dcm = false,
    };
    return esp_now_set_peer_rate_config(CSI2PCD_BCAST_MAC, &rate_config);
}

esp_err_t csi2pcd_wifi_espnow_init(uint8_t node_id)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_netif_init());

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));

    uint8_t node_mac[6];
    csi2pcd_get_node_mac(node_id, node_mac);
    ESP_ERROR_CHECK(esp_wifi_set_mac(WIFI_IF_STA, node_mac));

    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_band_mode(WIFI_BAND_MODE_5G_ONLY));

    wifi_country_t country = {
        .cc = {'U', 'S', ' '},
        .schan = 1,
        .nchan = 11,
        .max_tx_power = 20,
        .policy = WIFI_COUNTRY_POLICY_MANUAL,
        .wifi_5g_channel_mask = WIFI_CHANNEL_36 | WIFI_CHANNEL_40 |
                                WIFI_CHANNEL_44 | WIFI_CHANNEL_48 |
                                WIFI_CHANNEL_149 | WIFI_CHANNEL_153 |
                                WIFI_CHANNEL_157 | WIFI_CHANNEL_161,
    };
    ESP_ERROR_CHECK(esp_wifi_set_country(&country));

    wifi_protocols_t protocols = {
        .ghz_2g = WIFI_PROTOCOL_11N,
        .ghz_5g = WIFI_PROTOCOL_11N,
    };
    ESP_ERROR_CHECK(esp_wifi_set_protocols(WIFI_IF_STA, &protocols));

    wifi_bandwidths_t bandwidths = {
        .ghz_2g = WIFI_BW40,
        .ghz_5g = WIFI_BW40,
    };
    ESP_ERROR_CHECK(esp_wifi_set_bandwidths(WIFI_IF_STA, &bandwidths));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_set_pmk((const uint8_t *)"pmk1234567890123"));

    esp_now_peer_info_t peer = {
        .channel = 0, /* Follow current STA channel across hops */
        .ifidx = WIFI_IF_STA,
        .encrypt = false,
    };
    memcpy(peer.peer_addr, CSI2PCD_BCAST_MAC, 6);
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));

    ESP_ERROR_CHECK(csi2pcd_set_channel_ht40(CSI2PCD_HOME_CHANNEL));
    return ESP_OK;
}

static bool match_csi_frame_at(const uint8_t *buf, csi2pcd_rf_csi_frame_t *out_frame)
{
    csi2pcd_rf_csi_frame_t cand;
    memcpy(&cand, buf, sizeof(cand));
    if (cand.hdr.magic == CSI2PCD_RF_MAGIC &&
        cand.hdr.version == CSI2PCD_PROTO_VERSION &&
        cand.hdr.type == RF_PKT_CSI_FRAME) {
        *out_frame = cand;
        return true;
    }
    return false;
}

bool csi2pcd_extract_csi_frame_from_mpdu(const uint8_t *payload, uint16_t payload_len,
                                         csi2pcd_rf_csi_frame_t *out_frame)
{
    if (!payload || !out_frame || payload_len < sizeof(csi2pcd_rf_csi_frame_t)) {
        return false;
    }

    const size_t max_off = payload_len - sizeof(csi2pcd_rf_csi_frame_t);
    if (max_off >= 15 && match_csi_frame_at(payload + 15, out_frame)) {
        return true;
    }

    const size_t scan_limit = max_off < 32 ? max_off : 32;
    for (size_t off = 0; off <= scan_limit; ++off) {
        if (off == 15) {
            continue;
        }
        if (match_csi_frame_at(payload + off, out_frame)) {
            return true;
        }
    }
    return false;
}
