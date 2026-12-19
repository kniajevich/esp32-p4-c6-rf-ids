#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "sdkconfig.h"
#include "ids_dsp.h"

#if CONFIG_RF_DSI_WATERFALL_ENABLE
#include "esp_idf_version.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "esp_ldo_regulator.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_lcd_panel_ops.h"
#include "driver/ppa.h"

typedef struct {
    bool                   ready;
    esp_lcd_panel_handle_t panel;
    ppa_client_handle_t    ppa_fill;
    uint16_t              *fb;
    size_t                 fb_bytes;
    uint32_t               row_cursor;
} rf_waterfall_t;

static inline void rf_heat_to_rgb(uint8_t v, uint8_t *r, uint8_t *g, uint8_t *b) {
    if (v < 64) { *r = 0; *g = (uint8_t)(v * 4); *b = 180; }
    else if (v < 128) { *r = 0; *g = 255; *b = (uint8_t)(255 - (v - 64) * 4); }
    else if (v < 192) { *r = (uint8_t)((v - 128) * 4); *g = 255; *b = 0; }
    else { *r = 255; *g = (uint8_t)(255 - (v - 192) * 4); *b = 0; }
}

static inline void rf_waterfall_init(rf_waterfall_t *wf) {
    memset(wf, 0, sizeof(*wf));
    if (CONFIG_RF_DSI_BL_GPIO >= 0) {
        gpio_config_t bk = { .pin_bit_mask = 1ULL << CONFIG_RF_DSI_BL_GPIO, .mode = GPIO_MODE_OUTPUT };
        gpio_config(&bk);
        gpio_set_level(CONFIG_RF_DSI_BL_GPIO, 1);
    }
    esp_ldo_channel_handle_t ldo = NULL;
    esp_ldo_channel_config_t ldo_cfg = { .chan_id = 3, .voltage_mv = 2500 };
    if (esp_ldo_acquire_channel(&ldo_cfg, &ldo) != ESP_OK) return;

    esp_lcd_dsi_bus_handle_t bus = NULL;
    esp_lcd_dsi_bus_config_t bus_cfg = {
        .bus_id = 0, .num_data_lanes = 2,
        .phy_clk_src = MIPI_DSI_PHY_CLK_SRC_DEFAULT, .lane_bit_rate_mbps = 800,
    };
    if (esp_lcd_new_dsi_bus(&bus_cfg, &bus) != ESP_OK) return;

    esp_lcd_dpi_panel_config_t dpi_cfg = {
        .virtual_channel = 0,
        .dpi_clk_src = MIPI_DSI_DPI_CLK_SRC_DEFAULT,
        .dpi_clock_freq_mhz = 30,
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
        .in_color_format = LCD_COLOR_FMT_RGB565,
#else
        .pixel_format = LCD_COLOR_PIXEL_FORMAT_RGB565,
#endif
        .num_fbs = 1,
        .video_timing = {
            .h_size = CONFIG_RF_DSI_H_RES, .v_size = CONFIG_RF_DSI_V_RES,
            .hsync_pulse_width = 10, .hsync_back_porch = 20, .hsync_front_porch = 20,
            .vsync_pulse_width = 4, .vsync_back_porch = 10, .vsync_front_porch = 10,
        },
        .flags.use_dma2d = true,
    };
    if (esp_lcd_new_panel_dpi(bus, &dpi_cfg, &wf->panel) != ESP_OK) return;
    if (esp_lcd_panel_init(wf->panel) != ESP_OK) return;
    void *fb0 = NULL;
    if (esp_lcd_dpi_panel_get_frame_buffer(wf->panel, 1, &fb0) != ESP_OK || !fb0) return;
    wf->fb = (uint16_t *)fb0;
    wf->fb_bytes = ((size_t)CONFIG_RF_DSI_H_RES * CONFIG_RF_DSI_V_RES * 2U + 63U) & ~63U;

    ppa_client_config_t ppa_cfg = { .oper_type = PPA_OPERATION_FILL, .max_pending_trans_num = 1 };
    if (ppa_register_client(&ppa_cfg, &wf->ppa_fill) != ESP_OK) return;
    wf->row_cursor = 24;
    wf->ready = true;
}

static inline void rf_waterfall_push_row(rf_waterfall_t *wf, const rf_ids_view_t *view) {
    if (!wf->ready) return;
    const uint32_t bar_h = 20, row_h = 4;
    uint32_t col_w = (uint32_t)CONFIG_RF_DSI_H_RES / RF_IDS_NUM_BINS;

    ppa_fill_oper_config_t fc = {
        .out = {
            .buffer = wf->fb, .buffer_size = wf->fb_bytes,
            .pic_w = CONFIG_RF_DSI_H_RES, .pic_h = CONFIG_RF_DSI_V_RES,
            .block_offset_x = 0, .block_offset_y = 0,
            .fill_cm = PPA_FILL_COLOR_MODE_RGB565,
        },
        .fill_block_w = CONFIG_RF_DSI_H_RES, .fill_block_h = bar_h,
        .fill_argb_color = { .a = 0xFF,
            .r = (view->alert_active == 2) ? 240 : (view->alert_active == 1 ? 255 : 0),
            .g = (view->alert_active == 0) ? 180 : (view->alert_active == 1 ? 160 : 20),
            .b = 32 },
        .mode = PPA_TRANS_MODE_BLOCKING,
    };
    ppa_do_fill(wf->ppa_fill, &fc);

    for (uint32_t i = 0; i < RF_IDS_NUM_BINS; i++) {
        uint8_t r, g, b;
        rf_heat_to_rgb(view->heat[i], &r, &g, &b);
        fc.out.block_offset_x = i * col_w;
        fc.out.block_offset_y = wf->row_cursor;
        fc.fill_block_w = col_w;
        fc.fill_block_h = row_h;
        fc.fill_argb_color = (color_pixel_argb8888_data_t){ .a = 0xFF, .r = r, .g = g, .b = b };
        ppa_do_fill(wf->ppa_fill, &fc);
    }
    wf->row_cursor += row_h;
    if (wf->row_cursor + row_h > (uint32_t)CONFIG_RF_DSI_V_RES) wf->row_cursor = bar_h + 4;
}
#else
typedef struct { bool ready; } rf_waterfall_t;
static inline void rf_waterfall_init(rf_waterfall_t *wf) { wf->ready = false; }
static inline void rf_waterfall_push_row(rf_waterfall_t *wf, const rf_ids_view_t *view) { (void)wf; (void)view; }
#endif
