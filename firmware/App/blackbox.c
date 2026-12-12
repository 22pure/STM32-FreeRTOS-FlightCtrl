/**
 * @file    blackbox.c
 * @brief   Asynchronous circular W25Q64 flight blackbox with SPSC RAM staging & power-loss CRC16
 */

#include "blackbox.h"
#include "w25q64.h"
#include "ring_buffer.h"
#include "protocol.h"
#include "semphr.h"
#include "stm32f1xx.h"
#include <math.h>
#include <string.h>

/* Compile-time layout guard: record must be exact 32 bytes (8 records = 1 W25Q64 page) */
_Static_assert(sizeof(blackbox_record_t) == BB_RECORD_SIZE, "blackbox_record_t must be 32 bytes");

/* 1KB SPSC RAM staging buffer = 32 records = 160ms runway @ 200Hz (> 3x 45ms sector erase) */
#define BB_RAM_RB_SIZE          1024U
#define BB_DUMP_BATCH_RECORDS   3U    /* 3 * 32B = 96B per binary frame (fits 128B limit) */

static uint8_t           s_bb_rb_mem[BB_RAM_RB_SIZE];
static ring_buffer_t     s_bb_rb;
static uint8_t           s_page_buf[W25Q64_PAGE_SIZE];

static TaskHandle_t      s_flush_task  = NULL;
static SemaphoreHandle_t s_flash_mutex = NULL;

static volatile blackbox_stats_t s_stats = {0};
static uint32_t         s_seq_counter  = 0U;
static volatile uint8_t s_urgent_flush = 0U;

static bool record_is_valid(const uint8_t *raw, blackbox_record_t *out_rec)
{
    blackbox_record_t rec;
    memcpy(&rec, raw, sizeof(rec));
    if (rec.magic != BB_RECORD_MAGIC) {
        return false;
    }
    uint16_t calc = protocol_crc16_ccitt(raw, BB_RECORD_SIZE - 2U);
    if (rec.crc16 != calc) {
        return false;
    }
    if (out_rec != NULL) {
        *out_rec = rec;
    }
    return true;
}

/* Boot-time filesystem-less recovery: scan 256 sector headers to locate the highest
 * valid monotonic seq, then find the first erased (0xFFFF) page inside that sector.
 * Guarantees power-cycle continuity without overwriting previous crash logs. */
static void blackbox_recover_on_boot_locked(void)
{
    int32_t  best_sector = -1;
    uint32_t best_seq    = 0U;
    uint8_t  rec_buf[BB_RECORD_SIZE];
    blackbox_record_t rec;

    for (uint32_t sec = 0U; sec < BB_RING_SECTORS; ++sec) {
        uint32_t addr = sec * W25Q64_SECTOR_SIZE;
        if (!w25q64_read(addr, rec_buf, BB_RECORD_SIZE)) {
            continue;
        }
        if (record_is_valid(rec_buf, &rec)) {
            if (best_sector < 0 || rec.seq > best_seq) {
                best_sector = (int32_t)sec;
                best_seq    = rec.seq;
            }
        }
    }

    if (best_sector < 0) {
        s_stats.write_addr    = 0U;
        s_stats.pages_written = 0U;
        s_seq_counter         = 0U;
        return;
    }

    /* Scan the 16 pages inside best_sector to find exact next writable page & max_seq */
    uint32_t sec_base   = (uint32_t)best_sector * W25Q64_SECTOR_SIZE;
    uint32_t next_addr  = ((uint32_t)(best_sector + 1) % BB_RING_SECTORS) * W25Q64_SECTOR_SIZE;
    uint32_t max_seq    = best_seq;

    for (uint32_t pg = 0U; pg < (W25Q64_SECTOR_SIZE / W25Q64_PAGE_SIZE); ++pg) {
        uint32_t pg_addr = sec_base + pg * W25Q64_PAGE_SIZE;
        if (!w25q64_read(pg_addr, s_page_buf, W25Q64_PAGE_SIZE)) {
            break;
        }
        /* Check if page is erased (first 2 bytes == 0xFFFF) */
        if (s_page_buf[0] == 0xFFU && s_page_buf[1] == 0xFFU) {
            next_addr = pg_addr;
            break;
        }
        /* Scan all 8 records in this page to track highest valid seq */
        for (uint32_t r = 0U; r < BB_RECORDS_PER_PAGE; ++r) {
            if (record_is_valid(&s_page_buf[r * BB_RECORD_SIZE], &rec)) {
                if (rec.seq > max_seq) {
                    max_seq = rec.seq;
                }
            }
        }
    }

    s_stats.write_addr    = next_addr;
    s_stats.pages_written = next_addr / W25Q64_PAGE_SIZE;
    s_seq_counter         = max_seq + 1U;
}

void blackbox_init(TaskHandle_t flush_task)
{
    s_flush_task = flush_task;
    (void)rb_init(&s_bb_rb, s_bb_rb_mem, sizeof(s_bb_rb_mem));
    s_flash_mutex = xSemaphoreCreateMutex();
    memset((void *)&s_stats, 0, sizeof(s_stats));
    s_seq_counter  = 0U;
    s_urgent_flush = 0U;
}

bool blackbox_hw_probe(void)
{
    uint32_t id = 0UL;
    bool present = false;

    if (s_flash_mutex != NULL) {
        xSemaphoreTake(s_flash_mutex, portMAX_DELAY);
    }
    present = w25q64_init(&id);
    s_stats.jedec_id      = id;
    s_stats.flash_present = present ? 1U : 0U;
    if (present) {
        blackbox_recover_on_boot_locked();
    } else {
        s_stats.write_addr = 0U;
    }
    s_stats.recording = present ? 1U : 0U;
    if (s_flash_mutex != NULL) {
        xSemaphoreGive(s_flash_mutex);
    }
    return present;
}

void blackbox_push(float target_deg, float angle_deg, float rate_dps,
                   float u_cmd, uint16_t calc_us, uint16_t base_flags)
{
    if (!s_stats.flash_present || !s_stats.recording) {
        return;
    }

    uint32_t cyc_start = DWT->CYCCNT;

    uint16_t flags = base_flags;
    if (fabsf(angle_deg) > 25.0f) {
        flags |= BB_FLAG_HIGH_TILT;
    }
    if (fabsf(rate_dps) > 150.0f) {
        flags |= BB_FLAG_HIGH_RATE;
    }
    if (fabsf(u_cmd) >= 0.95f) {
        flags |= BB_FLAG_SATURATED;
    }

    blackbox_record_t rec;
    rec.magic      = BB_RECORD_MAGIC;
    rec.flags      = flags;
    rec.seq        = s_seq_counter++;
    rec.tick_ms    = (uint32_t)xTaskGetTickCount();
    rec.target_deg = target_deg;
    rec.angle_deg  = angle_deg;
    rec.rate_dps   = rate_dps;
    rec.u_cmd      = u_cmd;
    rec.calc_us    = calc_us;
    rec.crc16      = protocol_crc16_ccitt((const uint8_t *)&rec, BB_RECORD_SIZE - 2U);

    if ((flags & (BB_FLAG_HIGH_TILT | BB_FLAG_HIGH_RATE | BB_FLAG_SATURATED | BB_FLAG_FAILSAFE)) != 0U) {
        s_stats.event_records++;
    }

    /* Atomic 32-byte write into lock-free SPSC RAM staging ring buffer */
    if (rb_free(&s_bb_rb) >= BB_RECORD_SIZE) {
        (void)rb_write(&s_bb_rb, (const uint8_t *)&rec, BB_RECORD_SIZE);
        s_stats.records_pushed++;
        if (rb_used(&s_bb_rb) >= W25Q64_PAGE_SIZE && s_flush_task != NULL) {
            xTaskNotifyGive(s_flush_task);
        }
    } else {
        s_stats.records_dropped++;
    }

    uint32_t push_us = (DWT->CYCCNT - cyc_start) / 72U;
    if (push_us > s_stats.max_push_us) {
        s_stats.max_push_us = push_us;
    }
}

void blackbox_trigger_crash_flush(uint8_t fault_code, float target_deg,
                                  float angle_deg, float rate_dps)
{
    if (!s_stats.flash_present) {
        return;
    }
    uint16_t flags = BB_FLAG_FAILSAFE | (uint16_t)(((uint16_t)fault_code & 0x07U) << 8U);
    blackbox_push(target_deg, angle_deg, rate_dps, 0.0f, 0U, flags);
    s_urgent_flush = 1U;
    if (s_flush_task != NULL) {
        xTaskNotifyGive(s_flush_task);
    }
}

static void commit_page_buf_locked(void)
{
    uint32_t addr = s_stats.write_addr;

    /* Entering a fresh 4KB sector boundary: erase before writing (circular ring overwrite) */
    if ((addr & (W25Q64_SECTOR_SIZE - 1U)) == 0U) {
        TickType_t t0 = xTaskGetTickCount();
        bool ok_erase = w25q64_erase_sector_4k(addr);
        uint32_t dt_ms = (uint32_t)(xTaskGetTickCount() - t0);
        if (dt_ms > s_stats.max_erase_ms) {
            s_stats.max_erase_ms = dt_ms;
        }
        if (ok_erase) {
            s_stats.sectors_erased++;
        }
    }

    TickType_t tp0 = xTaskGetTickCount();
    bool ok_prog = w25q64_write_page(addr, s_page_buf, W25Q64_PAGE_SIZE);
    uint32_t prog_ms = (uint32_t)(xTaskGetTickCount() - tp0);
    if (prog_ms > s_stats.max_prog_ms) {
        s_stats.max_prog_ms = prog_ms;
    }

    if (ok_prog) {
        s_stats.pages_written++;
        addr += W25Q64_PAGE_SIZE;
        if (addr >= BB_RING_TOTAL_BYTES) {
            addr = 0U; /* Circular wrap-around */
        }
        s_stats.write_addr = addr;
    }
}

void blackbox_flush_task_step(void)
{
    if (!s_stats.flash_present) {
        return;
    }

    /* 1. Flush all complete 256-byte pages (8 records/page) */
    while (rb_used(&s_bb_rb) >= W25Q64_PAGE_SIZE) {
        if (rb_read(&s_bb_rb, s_page_buf, W25Q64_PAGE_SIZE) < W25Q64_PAGE_SIZE) {
            break;
        }
        if (xSemaphoreTake(s_flash_mutex, pdMS_TO_TICKS(500)) != pdTRUE) {
            break;
        }
        commit_page_buf_locked();
        xSemaphoreGive(s_flash_mutex);
    }

    /* 2. Crash Tail Flush: if FAILSAFE requested urgent flush, pad partial tail (<256B) with 0xFF and commit immediately */
    if (s_urgent_flush) {
        s_urgent_flush = 0U;
        uint32_t rem = rb_used(&s_bb_rb);
        if (rem > 0U && rem < W25Q64_PAGE_SIZE) {
            memset(s_page_buf, 0xFF, W25Q64_PAGE_SIZE);
            uint32_t got = rb_read(&s_bb_rb, s_page_buf, rem);
            if (got > 0U && xSemaphoreTake(s_flash_mutex, pdMS_TO_TICKS(500)) == pdTRUE) {
                commit_page_buf_locked();
                s_stats.crash_flushes++;
                xSemaphoreGive(s_flash_mutex);
            }
        }
    }
}

void blackbox_handle_cmd(const uint8_t *payload, uint8_t payload_len)
{
    if (payload == NULL || payload_len < 1U) {
        return;
    }

    uint8_t op = payload[0];

    switch (op) {
        case BB_OP_GET_STATUS: {
            blackbox_stats_t snap;
            blackbox_get_stats(&snap);
            (void)protocol_send_frame(PROTO_CMD_DUMP_LOG, (const uint8_t *)&snap, (uint8_t)sizeof(snap));
            break;
        }

        case BB_OP_SET_RECORDING: {
            uint8_t ack = 0x01U;
            if (payload_len >= 2U && s_stats.flash_present) {
                s_stats.recording = (payload[1] != 0U) ? 1U : 0U;
                ack = 0x00U;
            }
            (void)protocol_send_frame(PROTO_CMD_DUMP_LOG, &ack, 1U);
            break;
        }

        case BB_OP_CLEAR_LOG: {
            uint8_t ack = 0x01U;
            if (s_stats.flash_present && xSemaphoreTake(s_flash_mutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
                uint8_t prev_rec = s_stats.recording;
                s_stats.recording = 0U;
                /* Drain staging buffer */
                uint8_t dummy[32];
                while (rb_read(&s_bb_rb, dummy, sizeof(dummy)) > 0U) {}

                s_stats.write_addr      = 0U;
                s_stats.pages_written   = 0U;
                s_stats.records_pushed  = 0U;
                s_stats.records_dropped = 0U;
                s_stats.event_records   = 0U;
                s_stats.crash_flushes   = 0U;
                s_seq_counter           = 0U;
                /* Erase every non-blank sector in ring so boot recovery starts cleanly at 0 */
                uint8_t hdr2[2];
                for (uint32_t sec = 0U; sec < BB_RING_SECTORS; ++sec) {
                    uint32_t saddr = sec * W25Q64_SECTOR_SIZE;
                    if (w25q64_read(saddr, hdr2, 2U) && (hdr2[0] != 0xFFU || hdr2[1] != 0xFFU)) {
                        (void)w25q64_erase_sector_4k(saddr);
                        s_stats.sectors_erased++;
                    }
                }
                s_stats.recording = prev_rec;
                xSemaphoreGive(s_flash_mutex);
                ack = 0x00U;
            }
            (void)protocol_send_frame(PROTO_CMD_DUMP_LOG, &ack, 1U);
            break;
        }

        case BB_OP_DUMP_RANGE: {
            if (payload_len < 7U || !s_stats.flash_present) {
                uint32_t eof = 0xFFFFFFFFUL;
                (void)protocol_send_frame(PROTO_CMD_DUMP_LOG, (const uint8_t *)&eof, 4U);
                break;
            }

            uint32_t start_rec = 0U;
            uint16_t count_rec = 0U;
            memcpy(&start_rec, &payload[1], sizeof(start_rec));
            memcpy(&count_rec, &payload[5], sizeof(count_rec));

            uint8_t prev_rec = s_stats.recording;
            s_stats.recording = 0U;

            if (xSemaphoreTake(s_flash_mutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
                uint8_t chunk[BB_DUMP_BATCH_RECORDS * BB_RECORD_SIZE];
                uint32_t sent = 0U;

                while (sent < count_rec) {
                    uint32_t batch = count_rec - sent;
                    if (batch > BB_DUMP_BATCH_RECORDS) {
                        batch = BB_DUMP_BATCH_RECORDS;
                    }
                    uint32_t idx = (start_rec + sent) % BB_RING_MAX_RECORDS;
                    uint32_t addr = idx * BB_RECORD_SIZE;
                    uint32_t bytes = batch * BB_RECORD_SIZE;

                    /* Avoid crossing ring wrap boundary in a single read */
                    if (addr + bytes > BB_RING_TOTAL_BYTES) {
                        bytes = BB_RING_TOTAL_BYTES - addr;
                        batch = bytes / BB_RECORD_SIZE;
                    }

                    if (!w25q64_read(addr, chunk, bytes)) {
                        break;
                    }
                    (void)protocol_send_frame(PROTO_CMD_DUMP_LOG, chunk, (uint8_t)bytes);
                    sent += batch;
                }
                xSemaphoreGive(s_flash_mutex);
            }

            /* Send 4-byte EOF marker */
            uint32_t eof = 0xFFFFFFFFUL;
            (void)protocol_send_frame(PROTO_CMD_DUMP_LOG, (const uint8_t *)&eof, 4U);
            s_stats.recording = prev_rec;
            break;
        }

        default:
            break;
    }
}

void blackbox_get_stats(blackbox_stats_t *out_stats)
{
    if (out_stats == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    *out_stats = s_stats;
    taskEXIT_CRITICAL();
}
