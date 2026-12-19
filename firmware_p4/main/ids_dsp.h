#pragma once

#include <stdint.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "esp_dsp.h"
#include "rf_proto.h"

#define RF_IDS_NUM_BINS     16U
#define RF_DSP_FFT_LEN      64
#define RF_BSSID_TRACK_MAX  32

typedef struct {
    uint32_t pkt_cnt[RF_IDS_NUM_BINS];
    uint32_t byte_cnt[RF_IDS_NUM_BINS];
    int16_t  peak_rssi[RF_IDS_NUM_BINS];
    uint16_t deauth_cnt;
    uint16_t beacon_cnt;
    uint32_t c6_drops_prev;
    uint32_t c6_drops_now;
} rf_ids_accum_t;

typedef struct {
    uint32_t hash;
    int8_t   ema_rssi;
    uint8_t  hits;
} rf_bssid_track_t;

typedef struct {
    uint8_t  heat[RF_IDS_NUM_BINS];
    float    burst_peak_hz;
    uint8_t  alert_active;
} rf_ids_view_t;

typedef struct {
    portMUX_TYPE     mux;
    rf_ids_accum_t   acc;
    rf_bssid_track_t bssids[RF_BSSID_TRACK_MAX];
    rf_ids_view_t    view;
    float            energy_hist[RF_DSP_FFT_LEN];
    uint32_t         hist_idx;
    bool             fft_ready;
} rf_ids_ctx_t;

__attribute__((aligned(16))) static float s_fft_work[RF_DSP_FFT_LEN * 2];

static inline uint32_t rf_fnv1a_6(const uint8_t *b) {
    uint32_t h = 2166136261U;
    for (int i = 0; i < 6; i++) h = (h ^ b[i]) * 16777619U;
    return h;
}

static inline void rf_ids_init(rf_ids_ctx_t *ctx) {
    memset(ctx, 0, sizeof(*ctx));
    ctx->mux = (portMUX_TYPE)portMUX_INITIALIZER_UNLOCKED;
    for (int i = 0; i < (int)RF_IDS_NUM_BINS; i++) ctx->acc.peak_rssi[i] = -100;
    ctx->fft_ready = (dsps_fft2r_init_fc32(NULL, RF_DSP_FFT_LEN) == ESP_OK);
}

static inline uint8_t rf_map_bin(uint8_t rtype, uint8_t ch) {
    if (rtype == RF_RADIO_WIFI) return (ch >= 1 && ch <= 14) ? (uint8_t)(ch - 1U) : 0U;
    return (rtype == RF_RADIO_BLE) ? 14U : 15U;
}

static inline void rf_ids_ingest_batch(rf_ids_ctx_t *ctx, const uint8_t *payload, uint16_t plen, uint16_t c6_drops) {
    portENTER_CRITICAL(&ctx->mux);
    ctx->acc.c6_drops_now = c6_drops;
    uint16_t off = 0;
    while (off + sizeof(rf_record_hdr_t) <= plen) {
        const rf_record_hdr_t *rh = (const rf_record_hdr_t *)(payload + off);
        off += (uint16_t)sizeof(rf_record_hdr_t);
        uint16_t aligned = (uint16_t)((rh->cap_len + 3U) & ~3U);
        if (off + aligned > plen) break;
        const uint8_t *frame = payload + off;
        off += aligned;

        uint8_t bin = rf_map_bin(rh->radio_type, rh->channel);
        ctx->acc.pkt_cnt[bin]++;
        ctx->acc.byte_cnt[bin] += rh->raw_len;
        if (rh->rssi > ctx->acc.peak_rssi[bin]) ctx->acc.peak_rssi[bin] = rh->rssi;

        if (rh->radio_type == RF_RADIO_WIFI && rh->cap_len >= 24) {
            uint8_t ftype = (uint8_t)(frame[0] & 0xFCU);
            if (ftype == 0xC0U || ftype == 0xA0U) {
                ctx->acc.deauth_cnt++;
            } else if (ftype == 0x80U) {
                ctx->acc.beacon_cnt++;
                uint32_t bh = rf_fnv1a_6(frame + 16);
                uint32_t slot = bh & (RF_BSSID_TRACK_MAX - 1U);
                if (ctx->bssids[slot].hash == bh) {
                    int diff = (int)rh->rssi - (int)ctx->bssids[slot].ema_rssi;
                    if (diff < 0) diff = -diff;
                    if (diff >= 22 && ctx->bssids[slot].hits >= 3) ctx->bssids[slot].hits = 255;
                    else if (ctx->bssids[slot].hits < 254) ctx->bssids[slot].hits++;
                    ctx->bssids[slot].ema_rssi = (int8_t)((ctx->bssids[slot].ema_rssi * 3 + rh->rssi) / 4);
                } else {
                    ctx->bssids[slot].hash = bh;
                    ctx->bssids[slot].ema_rssi = rh->rssi;
                    ctx->bssids[slot].hits = 1;
                }
            }
        }
    }
    portEXIT_CRITICAL(&ctx->mux);
}

static inline bool rf_ids_tick_100ms(rf_ids_ctx_t *ctx, rf_ids_alert_t *out_alert) {
    rf_ids_accum_t snap;
    uint32_t evil_hash = 0;
    int8_t evil_rssi = -100;

    portENTER_CRITICAL(&ctx->mux);
    snap = ctx->acc;
    for (int i = 0; i < (int)RF_IDS_NUM_BINS; i++) {
        ctx->acc.pkt_cnt[i] = 0;
        ctx->acc.byte_cnt[i] = 0;
        ctx->acc.peak_rssi[i] = -100;
    }
    ctx->acc.deauth_cnt = 0;
    ctx->acc.beacon_cnt = 0;
    ctx->acc.c6_drops_prev = snap.c6_drops_now;
    for (int i = 0; i < RF_BSSID_TRACK_MAX; i++) {
        if (ctx->bssids[i].hits == 255) {
            evil_hash = ctx->bssids[i].hash;
            evil_rssi = ctx->bssids[i].ema_rssi;
            ctx->bssids[i].hits = 1;
            break;
        }
    }
    portEXIT_CRITICAL(&ctx->mux);

    float total_bytes = 0.0f;
    uint8_t hot_bins = 0, busiest_bin = 0;
    uint32_t max_pkts = 0;
    for (int i = 0; i < (int)RF_IDS_NUM_BINS; i++) {
        total_bytes += (float)snap.byte_cnt[i];
        if (snap.pkt_cnt[i] > max_pkts) { max_pkts = snap.pkt_cnt[i]; busiest_bin = (uint8_t)i; }
        uint32_t score = snap.pkt_cnt[i] * 6U;
        if (snap.peak_rssi[i] > -95) score += (uint32_t)((snap.peak_rssi[i] + 95) * 2);
        if (score > 255U) score = 255U;
        ctx->view.heat[i] = (uint8_t)score;
        if (score > 200U) hot_bins++;
    }

    ctx->energy_hist[ctx->hist_idx % RF_DSP_FFT_LEN] = total_bytes;
    ctx->hist_idx++;
    if (ctx->fft_ready) {
        for (int i = 0; i < RF_DSP_FFT_LEN; i++) {
            s_fft_work[i * 2 + 0] = ctx->energy_hist[(ctx->hist_idx + i) % RF_DSP_FFT_LEN];
            s_fft_work[i * 2 + 1] = 0.0f;
        }
        dsps_fft2r_fc32(s_fft_work, RF_DSP_FFT_LEN);
        dsps_bit_rev_fc32(s_fft_work, RF_DSP_FFT_LEN);
        dsps_cplx2reC_fc32(s_fft_work, RF_DSP_FFT_LEN);
        float max_mag = 0.0f;
        int peak_k = 1;
        for (int k = 1; k < RF_DSP_FFT_LEN / 2; k++) {
            float m = s_fft_work[k * 2] * s_fft_work[k * 2] + s_fft_work[k * 2 + 1] * s_fft_work[k * 2 + 1];
            if (m > max_mag) { max_mag = m; peak_k = k; }
        }
        ctx->view.burst_peak_hz = ((float)peak_k * 10.0f) / (float)RF_DSP_FFT_LEN;
    }

    memset(out_alert, 0, sizeof(*out_alert));
    uint32_t drop_delta = (snap.c6_drops_now >= snap.c6_drops_prev) ? (snap.c6_drops_now - snap.c6_drops_prev) : 0U;
    if (snap.deauth_cnt >= 12U) {
        out_alert->alert_type = RF_ALERT_DEAUTH_FLOOD;
        out_alert->severity = 2;
        out_alert->channel = (uint8_t)(busiest_bin + 1U);
        out_alert->rssi = snap.peak_rssi[busiest_bin];
        out_alert->metric_val = snap.deauth_cnt;
    } else if (evil_hash != 0U) {
        out_alert->alert_type = RF_ALERT_EVIL_TWIN;
        out_alert->severity = 2;
        out_alert->channel = (uint8_t)(busiest_bin + 1U);
        out_alert->rssi = evil_rssi;
        out_alert->aux_hash = evil_hash;
    } else if (snap.beacon_cnt >= 80U) {
        out_alert->alert_type = RF_ALERT_BEACON_SPAM;
        out_alert->severity = 1;
        out_alert->channel = (uint8_t)(busiest_bin + 1U);
        out_alert->rssi = snap.peak_rssi[busiest_bin];
        out_alert->metric_val = snap.beacon_cnt;
    } else if (drop_delta >= 50U || hot_bins >= 5U) {
        out_alert->alert_type = RF_ALERT_JAMMING;
        out_alert->severity = 2;
        out_alert->channel = (uint8_t)(busiest_bin + 1U);
        out_alert->rssi = snap.peak_rssi[busiest_bin];
        out_alert->metric_val = drop_delta + hot_bins;
    }
    ctx->view.alert_active = (out_alert->alert_type != RF_ALERT_NONE) ? out_alert->severity : 0U;
    return (out_alert->alert_type != RF_ALERT_NONE);
}
