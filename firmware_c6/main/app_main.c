#include <string.h>
#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"
#include "driver/sdio_slave.h"
#include "esp_wifi.h"
#include "esp_ieee802154.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "rf_proto.h"

static const char *TAG = "c6_rf_slave";

static uint32_t s_crc_lut[256];
static uint8_t *s_slots[RF_POOL_SLOT_COUNT];
static QueueHandle_t s_free_q;
static QueueHandle_t s_ready_q;
static TaskHandle_t s_sdio_task_hdl;

static portMUX_TYPE s_pack_mux = portMUX_INITIALIZER_UNLOCKED;
static int s_active_slot = -1;
static uint16_t s_active_off = 0;
static uint16_t s_seq_counter = 0;
static atomic_uint_fast32_t s_drop_total = 0;
static atomic_uint_fast8_t s_shed_level = 0;
static atomic_bool s_pending_overflow = false;
static esp_timer_handle_t s_flush_timer;

#define DEDUP_SIZE 32
typedef struct {
    uint32_t hash;
    uint32_t ts_ms;
} dedup_entry_t;
static dedup_entry_t s_dedup[DEDUP_SIZE];

#define ZIGBEE_ISR_RING_LEN 16
typedef struct {
    uint8_t  data[128];
    uint8_t  len;
    uint8_t  channel;
    int8_t   rssi;
    uint32_t ts_us;
} zigbee_isr_pkt_t;
static zigbee_isr_pkt_t s_zb_ring[ZIGBEE_ISR_RING_LEN];
static atomic_uint_fast8_t s_zb_head = 0;
static atomic_uint_fast8_t s_zb_tail = 0;

static inline uint32_t fnv1a_mac(const uint8_t *mac, uint8_t tag) {
    uint32_t h = 2166136261U ^ tag;
    for (int i = 0; i < 6; i++) h = (h ^ mac[i]) * 16777619U;
    return h;
}

static bool should_shed_beacon(const uint8_t *mac, uint8_t tag, uint32_t now_ms) {
    uint32_t h = fnv1a_mac(mac, tag);
    uint32_t idx = h & (DEDUP_SIZE - 1U);
    if (s_dedup[idx].hash == h && (now_ms - s_dedup[idx].ts_ms) < 200U) return true;
    s_dedup[idx].hash = h;
    s_dedup[idx].ts_ms = now_ms;
    return false;
}

static void seal_and_queue_locked(uint8_t extra_flags) {
    if (s_active_slot < 0 || s_active_off == 0) return;

    uint8_t *buf = s_slots[s_active_slot];
    rf_superframe_hdr_t *hdr = (rf_superframe_hdr_t *)buf;
    hdr->magic = RF_PROTO_MAGIC;
    uint8_t flags = extra_flags;
    if (atomic_exchange(&s_pending_overflow, false)) flags |= RF_FLAG_OVERFLOW;
    hdr->ver_flags = (uint8_t)((RF_PROTO_VERSION << 4) | (flags & 0x0FU));
    hdr->msg_type = RF_MSG_BATCH;
    hdr->seq = s_seq_counter++;
    hdr->payload_len = s_active_off;
    hdr->rx_drops_c6 = (uint16_t)atomic_load(&s_drop_total);
    hdr->ts_base_low = (uint16_t)(esp_timer_get_time() & 0xFFFFU);
    hdr->crc32c = rf_superframe_calc_crc(s_crc_lut, hdr, buf + sizeof(rf_superframe_hdr_t));

    int ready_idx = s_active_slot;
    int next_idx = -1;
    s_active_slot = (xQueueReceive(s_free_q, &next_idx, 0) == pdTRUE) ? next_idx : -1;
    s_active_off = 0;

    if (xQueueSend(s_ready_q, &ready_idx, 0) != pdTRUE) {
        xQueueSend(s_free_q, &ready_idx, 0);
        atomic_fetch_add(&s_drop_total, 1);
        atomic_store(&s_pending_overflow, true);
    } else if (s_sdio_task_hdl) {
        xTaskNotifyGive(s_sdio_task_hdl);
    }
}

static void rf_pack_record(uint8_t radio_type, uint8_t ch, int8_t rssi, uint8_t phy_flags,
                           uint32_t ts_us, const uint8_t *raw, uint16_t raw_len) {
    uint8_t shed = atomic_load(&s_shed_level);
    if (shed >= 2) {
        atomic_fetch_add(&s_drop_total, 1);
        atomic_store(&s_pending_overflow, true);
        return;
    }
    if (shed == 1) {
        uint32_t now_ms = ts_us / 1000U;
        if (radio_type == RF_RADIO_WIFI && raw_len >= 24 && (raw[0] & 0xFCU) == 0x80U) {
            if (should_shed_beacon(raw + 10, 1, now_ms)) return;
        } else if (radio_type == RF_RADIO_BLE && raw_len >= 8 && (raw[0] & 0x0FU) == 0x00U) {
            if (should_shed_beacon(raw + 2, 2, now_ms)) return;
        }
    }

    uint16_t cap_len = (raw_len > 1600U) ? 1600U : raw_len;
    uint16_t aligned_cap = (uint16_t)((cap_len + 3U) & ~3U);
    uint16_t rec_total = (uint16_t)(sizeof(rf_record_hdr_t) + aligned_cap);
    if (rec_total > RF_SUPERFRAME_MAX_PAYLOAD) return;

    portENTER_CRITICAL(&s_pack_mux);
    if (s_active_slot < 0) {
        int idx = -1;
        if (xQueueReceive(s_free_q, &idx, 0) == pdTRUE) {
            s_active_slot = idx;
            s_active_off = 0;
        } else {
            portEXIT_CRITICAL(&s_pack_mux);
            atomic_fetch_add(&s_drop_total, 1);
            atomic_store(&s_pending_overflow, true);
            return;
        }
    }

    if ((uint32_t)s_active_off + rec_total > RF_SUPERFRAME_MAX_PAYLOAD) {
        seal_and_queue_locked(0);
        if (s_active_slot < 0) {
            portEXIT_CRITICAL(&s_pack_mux);
            atomic_fetch_add(&s_drop_total, 1);
            atomic_store(&s_pending_overflow, true);
            return;
        }
    }

    uint8_t *dst = s_slots[s_active_slot] + sizeof(rf_superframe_hdr_t) + s_active_off;
    rf_record_hdr_t *rh = (rf_record_hdr_t *)dst;
    rh->radio_type = radio_type;
    rh->channel = ch;
    rh->rssi = rssi;
    rh->phy_flags = phy_flags;
    rh->ts_us = ts_us;
    rh->raw_len = raw_len;
    rh->cap_len = cap_len;
    memcpy(dst + sizeof(rf_record_hdr_t), raw, cap_len);
    if (aligned_cap > cap_len) {
        memset(dst + sizeof(rf_record_hdr_t) + cap_len, 0, aligned_cap - cap_len);
    }
    s_active_off += rec_total;
    portEXIT_CRITICAL(&s_pack_mux);
}

static void flush_timer_cb(void *arg) {
    portENTER_CRITICAL(&s_pack_mux);
    seal_and_queue_locked(RF_FLAG_FLUSH_TMO);
    portEXIT_CRITICAL(&s_pack_mux);
}

static void wifi_promisc_cb(void *buf, wifi_promiscuous_pkt_type_t type) {
    if (type == WIFI_PKT_MISC || buf == NULL) return;
    const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;
    uint16_t len = pkt->rx_ctrl.sig_len;
    if (len < 4 || len > 1600) return;
    uint8_t flags = (pkt->rx_ctrl.rx_state != 0) ? 0x01U : 0x00U;
#if CONFIG_SOC_WIFI_HE_SUPPORT
    flags |= (uint8_t)((pkt->rx_ctrl.cur_bb_format & 0x07U) << 1);
#else
    flags |= (uint8_t)((pkt->rx_ctrl.sig_mode & 0x07U) << 1);
#endif
    rf_pack_record(RF_RADIO_WIFI, (uint8_t)pkt->rx_ctrl.channel, (int8_t)pkt->rx_ctrl.rssi,
                   flags, (uint32_t)esp_timer_get_time(), pkt->payload, len);
}

static int ble_gap_event_cb(struct ble_gap_event *event, void *arg) {
    uint8_t ll_buf[2 + 6 + 255];
    if (event->type == BLE_GAP_EVENT_DISC) {
        const struct ble_gap_disc_desc *d = &event->disc;
        uint8_t pdu_type = 0x00;
        if (d->event_type == BLE_HCI_ADV_RPT_EVTYPE_DIR_IND) pdu_type = 0x01;
        else if (d->event_type == BLE_HCI_ADV_RPT_EVTYPE_NONCONN_IND) pdu_type = 0x02;
        else if (d->event_type == BLE_HCI_ADV_RPT_EVTYPE_SCAN_RSP) pdu_type = 0x04;
        else if (d->event_type == BLE_HCI_ADV_RPT_EVTYPE_SCAN_IND) pdu_type = 0x06;
        uint8_t adv_len = (d->length_data > 31) ? 31 : d->length_data;
        ll_buf[0] = (uint8_t)(pdu_type | ((d->addr.type != BLE_ADDR_PUBLIC) ? 0x40U : 0x00U));
        ll_buf[1] = (uint8_t)(6U + adv_len);
        memcpy(ll_buf + 2, d->addr.val, 6);
        if (adv_len > 0) memcpy(ll_buf + 8, d->data, adv_len);
        rf_pack_record(RF_RADIO_BLE, 37, d->rssi, 0x00U,
                       (uint32_t)esp_timer_get_time(), ll_buf, (uint16_t)(8U + adv_len));
    } else if (event->type == BLE_GAP_EVENT_EXT_DISC) {
        const struct ble_gap_ext_disc_desc *d = &event->ext_disc;
        uint8_t adv_len = (d->length_data > 240) ? 240 : d->length_data;
        ll_buf[0] = (uint8_t)(0x07U | ((d->addr.type != BLE_ADDR_PUBLIC) ? 0x40U : 0x00U));
        ll_buf[1] = (uint8_t)(6U + adv_len);
        memcpy(ll_buf + 2, d->addr.val, 6);
        if (adv_len > 0) memcpy(ll_buf + 8, d->data, adv_len);
        rf_pack_record(RF_RADIO_BLE, 37, d->rssi, (uint8_t)((d->prim_phy & 0x07U) << 1),
                       (uint32_t)esp_timer_get_time(), ll_buf, (uint16_t)(8U + adv_len));
    }
    return 0;
}

static void nimble_on_sync(void) {
    uint8_t own_addr_type;
    if (ble_hs_id_infer_auto(0, &own_addr_type) == 0) {
        struct ble_gap_disc_params params = {
            .itvl = 0x0060, .window = 0x0050,
            .filter_policy = BLE_HCI_SCAN_FILT_NO_WL,
            .passive = 1,
        };
        ble_gap_disc(own_addr_type, BLE_HS_FOREVER, &params, ble_gap_event_cb, NULL);
    }
}

static void nimble_host_task(void *param) {
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void IRAM_ATTR esp_ieee802154_receive_done(uint8_t *frame, esp_ieee802154_frame_info_t *frame_info) {
    uint8_t len = frame[0];
    if (len >= 5 && len <= 127) {
        uint8_t head = atomic_load_explicit(&s_zb_head, memory_order_relaxed);
        uint8_t next = (uint8_t)((head + 1U) & (ZIGBEE_ISR_RING_LEN - 1U));
        if (next != atomic_load_explicit(&s_zb_tail, memory_order_acquire)) {
            zigbee_isr_pkt_t *slot = &s_zb_ring[head];
            slot->len = len;
            slot->channel = frame_info->channel;
            slot->rssi = frame_info->rssi;
            slot->ts_us = (uint32_t)esp_timer_get_time();
            memcpy(slot->data, frame + 1, len);
            atomic_store_explicit(&s_zb_head, next, memory_order_release);
        }
    }
    esp_ieee802154_receive_handle_done(frame);
}

static void drain_zigbee_ring(void) {
    while (1) {
        uint8_t tail = atomic_load_explicit(&s_zb_tail, memory_order_relaxed);
        uint8_t head = atomic_load_explicit(&s_zb_head, memory_order_acquire);
        if (tail == head) break;
        zigbee_isr_pkt_t *slot = &s_zb_ring[tail];
        rf_pack_record(RF_RADIO_802154, slot->channel, slot->rssi, 0, slot->ts_us, slot->data, slot->len);
        atomic_store_explicit(&s_zb_tail, (uint8_t)((tail + 1U) & (ZIGBEE_ISR_RING_LEN - 1U)), memory_order_release);
    }
}

static void sdio_tx_task(void *arg) {
    s_sdio_task_hdl = xTaskGetCurrentTaskHandle();
    uint8_t *hb_buf = heap_caps_aligned_alloc(4, 64, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    bool hb_in_flight = false;
    uint32_t last_hb_ms = 0;

    while (1) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
        drain_zigbee_ring();

        void *done_arg = NULL;
        while (sdio_slave_send_get_finished(&done_arg, 0) == ESP_OK) {
            int free_idx = (int)(intptr_t)done_arg;
            if (free_idx == -1) hb_in_flight = false;
            else if (free_idx >= 0 && free_idx < (int)RF_POOL_SLOT_COUNT) xQueueSend(s_free_q, &free_idx, 0);
        }

        uint8_t host_credits = sdio_slave_read_reg(RF_SDIO_REG_CREDITS);
        UBaseType_t ready_cnt = uxQueueMessagesWaiting(s_ready_q);
        UBaseType_t free_cnt = uxQueueMessagesWaiting(s_free_q);
        uint32_t used_pct = ((RF_POOL_SLOT_COUNT - free_cnt) * 100U) / RF_POOL_SLOT_COUNT;

        if (host_credits == 0 || used_pct >= 80U) atomic_store(&s_shed_level, 2);
        else if (host_credits < 4 || used_pct >= 50U) atomic_store(&s_shed_level, 1);
        else atomic_store(&s_shed_level, 0);

        int tx_idx = -1;
        while (ready_cnt > 0 && xQueueReceive(s_ready_q, &tx_idx, 0) == pdTRUE) {
            const rf_superframe_hdr_t *hdr = (const rf_superframe_hdr_t *)s_slots[tx_idx];
            size_t tx_len = (sizeof(rf_superframe_hdr_t) + hdr->payload_len + 3U) & ~3U;
            if (tx_len > RF_SUPERFRAME_MAX_SIZE) tx_len = RF_SUPERFRAME_MAX_SIZE;
            if (sdio_slave_send_queue(s_slots[tx_idx], tx_len, (void *)(intptr_t)tx_idx, pdMS_TO_TICKS(100)) != ESP_OK) {
                xQueueSend(s_free_q, &tx_idx, 0);
                atomic_fetch_add(&s_drop_total, 1);
                break;
            }
            last_hb_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
            ready_cnt--;
            while (sdio_slave_send_get_finished(&done_arg, 0) == ESP_OK) {
                int free_idx = (int)(intptr_t)done_arg;
                if (free_idx == -1) hb_in_flight = false;
                else if (free_idx >= 0 && free_idx < (int)RF_POOL_SLOT_COUNT) xQueueSend(s_free_q, &free_idx, 0);
            }
        }

        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
        if (!hb_in_flight && (now_ms - last_hb_ms) >= 450U && hb_buf != NULL) {
            rf_superframe_hdr_t *hb = (rf_superframe_hdr_t *)hb_buf;
            memset(hb, 0, sizeof(*hb));
            hb->magic = RF_PROTO_MAGIC;
            hb->ver_flags = (uint8_t)(RF_PROTO_VERSION << 4);
            hb->msg_type = RF_MSG_HEARTBEAT;
            hb->seq = s_seq_counter++;
            hb->rx_drops_c6 = (uint16_t)atomic_load(&s_drop_total);
            hb->ts_base_low = (uint16_t)(now_ms & 0xFFFFU);
            hb->crc32c = rf_superframe_calc_crc(s_crc_lut, hb, NULL);
            if (sdio_slave_send_queue(hb_buf, sizeof(*hb), (void *)(intptr_t)-1, 0) == ESP_OK) {
                hb_in_flight = true;
                last_hb_ms = now_ms;
            }
        }
    }
}

static void radio_sched_task(void *arg) {
    uint8_t wifi_ch = 1, zb_ch = 11;
    uint32_t step = 0;
    while (1) {
        drain_zigbee_ring();
        uint8_t mode = sdio_slave_read_reg(RF_SDIO_REG_HOP_MODE);
        uint8_t lock_ch = sdio_slave_read_reg(RF_SDIO_REG_LOCK_CH);

        if (mode == RF_MODE_WIFI_LOCK) {
            esp_wifi_set_promiscuous(true);
            esp_wifi_set_channel((lock_ch >= 1 && lock_ch <= 13) ? lock_ch : 1, WIFI_SECOND_CHAN_NONE);
            vTaskDelay(pdMS_TO_TICKS(150));
        } else if (mode == RF_MODE_802154_ONLY) {
            esp_wifi_set_promiscuous(false);
            esp_ieee802154_set_channel((lock_ch >= 11 && lock_ch <= 26) ? lock_ch : zb_ch);
            esp_ieee802154_receive();
            vTaskDelay(pdMS_TO_TICKS(150));
            drain_zigbee_ring();
            if (++zb_ch > 26) zb_ch = 11;
        } else {
            esp_ieee802154_sleep();
            esp_wifi_set_promiscuous(true);
            esp_wifi_set_channel(wifi_ch, WIFI_SECOND_CHAN_NONE);
            vTaskDelay(pdMS_TO_TICKS(140));
            if ((step % 4U) == 3U && mode == RF_MODE_TRI_AUTO) {
                esp_wifi_set_promiscuous(false);
                esp_ieee802154_set_channel(zb_ch);
                esp_ieee802154_receive();
                vTaskDelay(pdMS_TO_TICKS(80));
                drain_zigbee_ring();
                esp_ieee802154_sleep();
                if (++zb_ch > 26) zb_ch = 11;
            }
            if (++wifi_ch > 13) wifi_ch = 1;
            step++;
        }
    }
}

void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }
    rf_crc32c_init_lut(s_crc_lut);
    s_free_q = xQueueCreate(RF_POOL_SLOT_COUNT, sizeof(int));
    s_ready_q = xQueueCreate(RF_POOL_SLOT_COUNT, sizeof(int));
    for (int i = 0; i < (int)RF_POOL_SLOT_COUNT; i++) {
        s_slots[i] = heap_caps_aligned_alloc(4, RF_SUPERFRAME_MAX_SIZE, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        assert(s_slots[i] != NULL);
        xQueueSend(s_free_q, &i, 0);
    }

    sdio_slave_config_t sdio_cfg = {
        .timing = SDIO_SLAVE_TIMING_PSEND_PSAMPLE,
        .sending_mode = SDIO_SLAVE_SEND_PACKET,
        .send_queue_size = RF_POOL_SLOT_COUNT,
        .recv_buffer_size = 512,
    };
    ESP_ERROR_CHECK(sdio_slave_initialize(&sdio_cfg));
    sdio_slave_write_reg(RF_SDIO_REG_CREDITS, RF_POOL_SLOT_COUNT);
    sdio_slave_write_reg(RF_SDIO_REG_HOP_MODE, RF_MODE_TRI_AUTO);
    sdio_slave_write_reg(RF_SDIO_REG_LOCK_CH, 1);
    sdio_slave_set_host_intena(SDIO_SLAVE_HOSTINT_SEND_NEW_PACKET | SDIO_SLAVE_HOSTINT_BIT0);
    ESP_ERROR_CHECK(sdio_slave_start());

    const esp_timer_create_args_t tmr_args = { .callback = &flush_timer_cb, .name = "rf_flush" };
    ESP_ERROR_CHECK(esp_timer_create(&tmr_args, &s_flush_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(s_flush_timer, 2000));

    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wcfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_NULL));
    ESP_ERROR_CHECK(esp_wifi_start());
    wifi_promiscuous_filter_t pflt = {
        .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA | WIFI_PROMIS_FILTER_MASK_CTRL
    };
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_filter(&pflt));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_rx_cb(&wifi_promisc_cb));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));

    ESP_ERROR_CHECK(esp_ieee802154_enable());
    ESP_ERROR_CHECK(esp_ieee802154_set_promiscuous(true));

    ESP_ERROR_CHECK(nimble_port_init());
    ble_hs_cfg.sync_cb = nimble_on_sync;
    nimble_port_freertos_init(nimble_host_task);

    xTaskCreate(sdio_tx_task, "sdio_tx", 4096, NULL, 10, &s_sdio_task_hdl);
    xTaskCreate(radio_sched_task, "radio_sched", 4096, NULL, 6, NULL);
    ESP_LOGI(TAG, "Tri-radio RF Slave online");
}
