#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/sdmmc_host.h"
#include "sdmmc_cmd.h"
#include "esp_serial_slave_link/essl_sdio.h"
#include "tinyusb.h"
#include "tinyusb_default_config.h"
#include "tinyusb_cdc_acm.h"
#include "rf_proto.h"
#include "mem_map.h"
#include "ids_dsp.h"
#include "ui_waterfall.h"

static const char *TAG = "p4_rf_host";
#define RF_SLAVE_NEW_PKT_INT_BIT  BIT(23)

typedef struct {
    int      slot_idx;
    uint16_t len;
} usb_tx_item_t;

static rf_p4_mem_t s_mem;
static rf_ids_ctx_t s_ids;
static rf_waterfall_t s_wf;
static QueueHandle_t s_l2_free_q;
static QueueHandle_t s_usb_tx_q;
static QueueHandle_t s_alert_q;
static atomic_uint_fast8_t s_cmd_hop_mode = RF_MODE_TRI_AUTO;
static atomic_uint_fast8_t s_cmd_lock_ch = 1;
static atomic_bool s_cmd_dirty = false;
static atomic_bool s_dump_blackbox = false;

static void c6_hw_reset(void) {
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << CONFIG_RF_C6_EN_GPIO),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io);
    gpio_set_level(CONFIG_RF_C6_EN_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(25));
    gpio_set_level(CONFIG_RF_C6_EN_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(350));
}

static void psram_blackbox_push(const uint8_t *src, size_t len) {
    uint32_t head = atomic_load_explicit(&s_mem.bb_head, memory_order_relaxed);
    uint32_t next = (head + 1U) % s_mem.psram_bb_slots;
    uint32_t tail = atomic_load_explicit(&s_mem.bb_tail, memory_order_acquire);
    if (next == tail) {
        atomic_store_explicit(&s_mem.bb_tail, (tail + 1U) % s_mem.psram_bb_slots, memory_order_release);
    }
    uint8_t *dst = s_mem.psram_blackbox + (size_t)head * RF_P4_RX_SLOT_SIZE;
    memcpy(dst, src, len);
    esp_cache_msync(dst, RF_P4_RX_SLOT_SIZE, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
    atomic_store_explicit(&s_mem.bb_head, next, memory_order_release);
    atomic_fetch_add(&s_mem.tcm_stats->blackbox_writes, 1);
}

static void usb_cdc_rx_cb(int itf, cdcacm_event_t *event) {
    uint8_t rx[64];
    size_t rx_len = 0;
    if (tinyusb_cdcacm_read(itf, rx, sizeof(rx) - 1, &rx_len) == ESP_OK && rx_len > 0) {
        rx[rx_len] = '\0';
        if (rx[0] == 'H') {
            uint8_t m = (atomic_load(&s_cmd_hop_mode) == RF_MODE_TRI_AUTO) ? RF_MODE_WIFI_LOCK : RF_MODE_TRI_AUTO;
            atomic_store(&s_cmd_hop_mode, m);
            atomic_store(&s_cmd_dirty, true);
        } else if (rx[0] == 'C' && rx_len >= 2) {
            int ch = atoi((const char *)&rx[1]);
            if (ch >= 1 && ch <= 26) {
                atomic_store(&s_cmd_lock_ch, (uint8_t)ch);
                atomic_store(&s_cmd_hop_mode, (ch > 13) ? RF_MODE_802154_ONLY : RF_MODE_WIFI_LOCK);
                atomic_store(&s_cmd_dirty, true);
            }
        } else if (rx[0] == 'B') {
            atomic_store(&s_dump_blackbox, true);
        }
    }
}

static void usb_write_all(const uint8_t *buf, size_t len) {
    size_t off = 0;
    while (off < len && tud_cdc_n_connected(TINYUSB_CDC_ACM_0)) {
        size_t queued = tinyusb_cdcacm_write_queue(TINYUSB_CDC_ACM_0, buf + off, len - off);
        off += queued;
        if (queued == 0 || off == len) {
            tinyusb_cdcacm_write_flush(TINYUSB_CDC_ACM_0, pdMS_TO_TICKS(10));
            if (queued == 0) vTaskDelay(pdMS_TO_TICKS(1));
        }
    }
}

static void dsp_ui_task(void *arg) {
    rf_waterfall_init(&s_wf);
    rf_ids_alert_t alert;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(100));
        if (rf_ids_tick_100ms(&s_ids, &alert)) {
            xQueueSend(s_alert_q, &alert, 0);
        }
        rf_waterfall_push_row(&s_wf, &s_ids.view);
    }
}

static void usb_tx_task(void *arg) {
    usb_tx_item_t item;
    rf_ids_alert_t alert;
    uint16_t alert_seq = 0;
    uint8_t alert_frame[sizeof(rf_superframe_hdr_t) + sizeof(rf_ids_alert_t)];

    while (1) {
        while (xQueueReceive(s_alert_q, &alert, 0) == pdTRUE) {
            if (tud_cdc_n_connected(TINYUSB_CDC_ACM_0)) {
                rf_superframe_hdr_t *ah = (rf_superframe_hdr_t *)alert_frame;
                ah->magic = RF_PROTO_MAGIC;
                ah->ver_flags = (uint8_t)(RF_PROTO_VERSION << 4);
                ah->msg_type = RF_MSG_IDS_ALERT;
                ah->seq = alert_seq++;
                ah->payload_len = sizeof(rf_ids_alert_t);
                ah->rx_drops_c6 = (uint16_t)atomic_load(&s_mem.tcm_stats->c6_drops);
                ah->ts_base_low = (uint16_t)(esp_timer_get_time() & 0xFFFFU);
                memcpy(alert_frame + sizeof(*ah), &alert, sizeof(alert));
                ah->crc32c = rf_superframe_calc_crc(s_mem.tcm_crc_lut, ah, alert_frame + sizeof(*ah));
                usb_write_all(alert_frame, sizeof(alert_frame));
            }
        }

        if (atomic_exchange(&s_dump_blackbox, false) && tud_cdc_n_connected(TINYUSB_CDC_ACM_0)) {
            while (tud_cdc_n_connected(TINYUSB_CDC_ACM_0)) {
                uint32_t tail = atomic_load_explicit(&s_mem.bb_tail, memory_order_relaxed);
                uint32_t head = atomic_load_explicit(&s_mem.bb_head, memory_order_acquire);
                if (tail == head) break;
                const uint8_t *src = s_mem.psram_blackbox + (size_t)tail * RF_P4_RX_SLOT_SIZE;
                esp_cache_msync((void *)src, RF_P4_RX_SLOT_SIZE, ESP_CACHE_MSYNC_FLAG_DIR_M2C);
                const rf_superframe_hdr_t *hdr = (const rf_superframe_hdr_t *)src;
                if (hdr->magic == RF_PROTO_MAGIC && hdr->payload_len <= RF_SUPERFRAME_MAX_PAYLOAD) {
                    usb_write_all(src, sizeof(rf_superframe_hdr_t) + hdr->payload_len);
                }
                atomic_store_explicit(&s_mem.bb_tail, (tail + 1U) % s_mem.psram_bb_slots, memory_order_release);
            }
        }

        if (xQueueReceive(s_usb_tx_q, &item, pdMS_TO_TICKS(20)) == pdTRUE) {
            const uint8_t *buf = s_mem.l2_rx_slots[item.slot_idx];
            if (tud_cdc_n_connected(TINYUSB_CDC_ACM_0)) usb_write_all(buf, item.len);
            else psram_blackbox_push(buf, item.len);
            xQueueSend(s_l2_free_q, &item.slot_idx, 0);
        }
    }
}

static void sdio_rx_task(void *arg) {
    uint16_t expected_seq = 0;
    bool first_seq = true;

    while (1) {
        c6_hw_reset();
        sdmmc_host_t host = SDMMC_HOST_DEFAULT();
        host.slot = SDMMC_HOST_SLOT_1;
        host.flags &= ~(SDMMC_HOST_FLAG_8BIT | SDMMC_HOST_FLAG_DDR);
        host.max_freq_khz = CONFIG_RF_SDIO_FREQ_KHZ;

        sdmmc_slot_config_t slot_cfg = SDMMC_SLOT_CONFIG_DEFAULT();
        slot_cfg.width = 4;
        slot_cfg.clk = CONFIG_RF_SDIO_CLK_GPIO;
        slot_cfg.cmd = CONFIG_RF_SDIO_CMD_GPIO;
        slot_cfg.d0  = CONFIG_RF_SDIO_D0_GPIO;
        slot_cfg.d1  = CONFIG_RF_SDIO_D1_GPIO;
        slot_cfg.d2  = CONFIG_RF_SDIO_D2_GPIO;
        slot_cfg.d3  = CONFIG_RF_SDIO_D3_GPIO;

        if (sdmmc_host_init() != ESP_OK || sdmmc_host_init_slot(SDMMC_HOST_SLOT_1, &slot_cfg) != ESP_OK) {
            sdmmc_host_deinit();
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        sdmmc_card_t *card = calloc(1, sizeof(sdmmc_card_t));
        if (sdmmc_card_init(&host, card) != ESP_OK) {
            ESP_LOGE(TAG, "SDIO C6 probe failed, resetting...");
            free(card);
            sdmmc_host_deinit();
            atomic_fetch_add(&s_mem.tcm_stats->c6_resets, 1);
            continue;
        }

        essl_handle_t essl = NULL;
        essl_sdio_config_t essl_cfg = { .card = card, .recv_buffer_size = 512 };
        ESP_ERROR_CHECK(essl_sdio_init_dev(&essl, &essl_cfg));
        ESP_ERROR_CHECK(essl_init(essl, 1000));
        ESP_LOGI(TAG, "SDIO 4-bit UP @ %d kHz", CONFIG_RF_SDIO_FREQ_KHZ);

        uint64_t last_rx_ms = (uint64_t)(esp_timer_get_time() / 1000ULL);
        bool link_alive = true;
        first_seq = true;

        while (link_alive) {
            if (atomic_exchange(&s_cmd_dirty, false)) {
                essl_write_reg(essl, RF_SDIO_REG_HOP_MODE, atomic_load(&s_cmd_hop_mode), NULL, 20);
                essl_write_reg(essl, RF_SDIO_REG_LOCK_CH, atomic_load(&s_cmd_lock_ch), NULL, 20);
            }

            if (essl_wait_int(essl, 150) == ESP_OK) {
                uint32_t intr_raw = 0, intr_st = 0;
                if (essl_get_intr(essl, &intr_raw, &intr_st, 50) == ESP_OK) {
                    essl_clear_intr(essl, intr_raw, 50);
                    if (intr_raw & RF_SLAVE_NEW_PKT_INT_BIT) {
                        while (1) {
                            int slot_idx = -1;
                            if (xQueueReceive(s_l2_free_q, &slot_idx, 0) != pdTRUE) {
                                usb_tx_item_t drop_it;
                                if (xQueueReceive(s_usb_tx_q, &drop_it, 0) == pdTRUE) {
                                    psram_blackbox_push(s_mem.l2_rx_slots[drop_it.slot_idx], drop_it.len);
                                    slot_idx = drop_it.slot_idx;
                                } else {
                                    break;
                                }
                            }

                            uint8_t *rx_buf = s_mem.l2_rx_slots[slot_idx];
                            size_t rx_len = 0;
                            esp_err_t pret = essl_get_packet(essl, rx_buf, RF_P4_RX_SLOT_SIZE, &rx_len, 25);
                            if (pret == ESP_ERR_NOT_FOUND) {
                                xQueueSend(s_l2_free_q, &slot_idx, 0);
                                break;
                            }
                            if (pret != ESP_OK && pret != ESP_ERR_NOT_FINISHED) {
                                xQueueSend(s_l2_free_q, &slot_idx, 0);
                                link_alive = false;
                                break;
                            }

                            last_rx_ms = (uint64_t)(esp_timer_get_time() / 1000ULL);
                            if (rx_len >= sizeof(rf_superframe_hdr_t)) {
                                const rf_superframe_hdr_t *hdr = (const rf_superframe_hdr_t *)rx_buf;
                                if (hdr->magic == RF_PROTO_MAGIC && hdr->payload_len <= RF_SUPERFRAME_MAX_PAYLOAD) {
                                    uint32_t crc = rf_superframe_calc_crc(s_mem.tcm_crc_lut, hdr, rx_buf + sizeof(rf_superframe_hdr_t));
                                    if (crc == hdr->crc32c) {
                                        if (!first_seq && hdr->seq != expected_seq) atomic_fetch_add(&s_mem.tcm_stats->seq_gaps, 1);
                                        first_seq = false;
                                        expected_seq = (uint16_t)(hdr->seq + 1U);
                                        atomic_store(&s_mem.tcm_stats->c6_drops, hdr->rx_drops_c6);
                                        atomic_fetch_add(&s_mem.tcm_stats->rx_superframes, 1);
                                        atomic_fetch_add(&s_mem.tcm_stats->rx_bytes, rx_len);

                                        if (hdr->msg_type == RF_MSG_BATCH && hdr->payload_len > 0) {
                                            rf_ids_ingest_batch(&s_ids, rx_buf + sizeof(rf_superframe_hdr_t), hdr->payload_len, hdr->rx_drops_c6);
                                            usb_tx_item_t tx_it = { .slot_idx = slot_idx, .len = (uint16_t)(sizeof(rf_superframe_hdr_t) + hdr->payload_len) };
                                            if (xQueueSend(s_usb_tx_q, &tx_it, 0) != pdTRUE) {
                                                psram_blackbox_push(rx_buf, tx_it.len);
                                                xQueueSend(s_l2_free_q, &slot_idx, 0);
                                            }
                                        } else {
                                            xQueueSend(s_l2_free_q, &slot_idx, 0);
                                        }
                                    } else {
                                        atomic_fetch_add(&s_mem.tcm_stats->crc_errors, 1);
                                        xQueueSend(s_l2_free_q, &slot_idx, 0);
                                    }
                                } else {
                                    xQueueSend(s_l2_free_q, &slot_idx, 0);
                                }
                            } else {
                                xQueueSend(s_l2_free_q, &slot_idx, 0);
                            }
                            if (pret == ESP_OK) break;
                        }
                    }
                }
            }

            essl_write_reg(essl, RF_SDIO_REG_CREDITS, (uint8_t)uxQueueMessagesWaiting(s_l2_free_q), NULL, 10);
            uint64_t now_ms = (uint64_t)(esp_timer_get_time() / 1000ULL);
            if ((now_ms - last_rx_ms) > 1500ULL) {
                ESP_LOGW(TAG, "C6 heartbeat timeout -> resetting C6");
                atomic_fetch_add(&s_mem.tcm_stats->c6_resets, 1);
                link_alive = false;
            }
        }

        essl_sdio_deinit_dev(essl);
        free(card);
        sdmmc_host_deinit();
    }
}

void app_main(void) {
    rf_p4_mem_init(&s_mem);
    rf_ids_init(&s_ids);
    s_l2_free_q = xQueueCreate(RF_POOL_SLOT_COUNT, sizeof(int));
    s_usb_tx_q = xQueueCreate(RF_POOL_SLOT_COUNT, sizeof(usb_tx_item_t));
    s_alert_q = xQueueCreate(16, sizeof(rf_ids_alert_t));
    for (int i = 0; i < (int)RF_POOL_SLOT_COUNT; i++) xQueueSend(s_l2_free_q, &i, 0);

    tinyusb_config_t tusb_cfg = TINYUSB_DEFAULT_CONFIG();
    ESP_ERROR_CHECK(tinyusb_driver_install(&tusb_cfg));
    const tinyusb_config_cdcacm_t acm_cfg = {
        .cdc_port = TINYUSB_CDC_ACM_0,
        .callback_rx = &usb_cdc_rx_cb,
    };
    ESP_ERROR_CHECK(tinyusb_cdcacm_init(&acm_cfg));

    xTaskCreatePinnedToCore(sdio_rx_task, "sdio_rx", 6144, NULL, 10, NULL, 0);
    xTaskCreatePinnedToCore(usb_tx_task, "usb_tx", 6144, NULL, 9, NULL, 1);
    xTaskCreatePinnedToCore(dsp_ui_task, "dsp_ui", 6144, NULL, 4, NULL, 1);
    ESP_LOGI(TAG, "P4 RF IDS Phase 2 online (PSRAM slots: %lu)", (unsigned long)s_mem.psram_bb_slots);
}
