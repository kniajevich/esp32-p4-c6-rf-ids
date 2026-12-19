#pragma once

#include <stdint.h>
#include <stdatomic.h>
#include "esp_heap_caps.h"
#include "esp_cache.h"
#include "rf_proto.h"

#define RF_PSRAM_MAX_BLACKBOX_BYTES  (24U * 1024U * 1024U)
#define RF_PSRAM_FALLBACK_BYTES      (4U * 1024U * 1024U)

typedef struct {
    atomic_uint_fast64_t rx_superframes;
    atomic_uint_fast64_t rx_bytes;
    atomic_uint_fast32_t crc_errors;
    atomic_uint_fast32_t seq_gaps;
    atomic_uint_fast32_t c6_drops;
    atomic_uint_fast32_t c6_resets;
    atomic_uint_fast32_t blackbox_writes;
} rf_p4_stats_t;

typedef struct {
    uint32_t      *tcm_crc_lut;
    rf_p4_stats_t *tcm_stats;
    uint8_t       *l2_rx_slots[RF_POOL_SLOT_COUNT];
    uint8_t       *psram_blackbox;
    uint32_t       psram_bb_slots;
    atomic_uint_fast32_t bb_head;
    atomic_uint_fast32_t bb_tail;
} rf_p4_mem_t;

static inline void rf_p4_mem_init(rf_p4_mem_t *m) {
    m->tcm_crc_lut = (uint32_t *)heap_caps_aligned_alloc(4, 256 * sizeof(uint32_t), MALLOC_CAP_TCM);
    if (!m->tcm_crc_lut) m->tcm_crc_lut = (uint32_t *)heap_caps_aligned_alloc(4, 256 * sizeof(uint32_t), MALLOC_CAP_INTERNAL);
    assert(m->tcm_crc_lut != NULL);
    rf_crc32c_init_lut(m->tcm_crc_lut);

    m->tcm_stats = (rf_p4_stats_t *)heap_caps_aligned_alloc(4, sizeof(rf_p4_stats_t), MALLOC_CAP_TCM);
    if (!m->tcm_stats) m->tcm_stats = (rf_p4_stats_t *)heap_caps_aligned_alloc(4, sizeof(rf_p4_stats_t), MALLOC_CAP_INTERNAL);
    assert(m->tcm_stats != NULL);
    *m->tcm_stats = (rf_p4_stats_t){0};

    for (int i = 0; i < (int)RF_POOL_SLOT_COUNT; i++) {
        m->l2_rx_slots[i] = (uint8_t *)heap_caps_aligned_alloc(
            64, RF_P4_RX_SLOT_SIZE, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_CACHE_ALIGNED);
        assert(m->l2_rx_slots[i] != NULL);
    }

    size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
    size_t bb_bytes = (largest >= RF_PSRAM_MAX_BLACKBOX_BYTES + (2U * 1024U * 1024U))
                      ? RF_PSRAM_MAX_BLACKBOX_BYTES : RF_PSRAM_FALLBACK_BYTES;
    m->psram_blackbox = (uint8_t *)heap_caps_aligned_alloc(
        64, bb_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_CACHE_ALIGNED);
    assert(m->psram_blackbox != NULL);
    m->psram_bb_slots = (uint32_t)(bb_bytes / RF_P4_RX_SLOT_SIZE);
    atomic_store(&m->bb_head, 0);
    atomic_store(&m->bb_tail, 0);
}
