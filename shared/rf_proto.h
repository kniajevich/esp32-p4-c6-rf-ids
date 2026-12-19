#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#define RF_PROTO_MAGIC          0x4652U
#define RF_PROTO_VERSION        0x02U

#define RF_SUPERFRAME_MAX_SIZE  3584U
#define RF_P4_RX_SLOT_SIZE      4096U
#define RF_POOL_SLOT_COUNT      16U

#define RF_FLAG_OVERFLOW        (1U << 0)
#define RF_FLAG_FLUSH_TMO       (1U << 1)

#define RF_SDIO_REG_CREDITS     0U
#define RF_SDIO_REG_HOP_MODE    1U
#define RF_SDIO_REG_LOCK_CH     2U

typedef enum {
    RF_MSG_BATCH     = 0x01,
    RF_MSG_IDS_ALERT = 0x03,
    RF_MSG_HEARTBEAT = 0xFF,
} rf_msg_type_t;

typedef enum {
    RF_RADIO_WIFI    = 1,
    RF_RADIO_BLE     = 2,
    RF_RADIO_802154  = 3,
} rf_radio_type_t;

typedef enum {
    RF_MODE_TRI_AUTO    = 0,
    RF_MODE_WIFI_LOCK   = 1,
    RF_MODE_BLE_ONLY    = 2,
    RF_MODE_802154_ONLY = 3,
} rf_hop_mode_t;

typedef enum {
    RF_ALERT_NONE          = 0,
    RF_ALERT_DEAUTH_FLOOD  = 1,
    RF_ALERT_BEACON_SPAM   = 2,
    RF_ALERT_EVIL_TWIN     = 3,
    RF_ALERT_JAMMING       = 4,
} rf_alert_type_t;

typedef struct __attribute__((packed)) {
    uint16_t magic;
    uint8_t  ver_flags;
    uint8_t  msg_type;
    uint16_t seq;
    uint16_t payload_len;
    uint16_t rx_drops_c6;
    uint16_t ts_base_low;
    uint32_t crc32c;
} rf_superframe_hdr_t;

typedef struct __attribute__((packed)) {
    uint8_t  radio_type;
    uint8_t  channel;
    int8_t   rssi;
    uint8_t  phy_flags;
    uint32_t ts_us;
    uint16_t raw_len;
    uint16_t cap_len;
} rf_record_hdr_t;

typedef struct __attribute__((packed)) {
    uint8_t  alert_type;
    uint8_t  severity;
    uint8_t  channel;
    int8_t   rssi;
    uint32_t metric_val;
    uint32_t aux_hash;
} rf_ids_alert_t;

#define RF_SUPERFRAME_MAX_PAYLOAD (RF_SUPERFRAME_MAX_SIZE - sizeof(rf_superframe_hdr_t))

static inline void rf_crc32c_init_lut(uint32_t *lut) {
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t crc = i;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 1U) ? ((crc >> 1) ^ 0x82F63B78UL) : (crc >> 1);
        }
        lut[i] = crc;
    }
}

static inline uint32_t rf_crc32c_update(const uint32_t *lut, uint32_t crc, const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    crc ^= 0xFFFFFFFFUL;
    for (size_t i = 0; i < len; i++) {
        crc = lut[(crc ^ p[i]) & 0xFFU] ^ (crc >> 8);
    }
    return crc ^ 0xFFFFFFFFUL;
}

static inline uint32_t rf_superframe_calc_crc(const uint32_t *lut, const rf_superframe_hdr_t *hdr, const uint8_t *payload) {
    uint32_t c = rf_crc32c_update(lut, 0U, hdr, offsetof(rf_superframe_hdr_t, crc32c));
    if (hdr->payload_len > 0U && payload != NULL) {
        c = rf_crc32c_update(lut, c, payload, hdr->payload_len);
    }
    return c;
}
