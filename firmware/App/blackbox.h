/**
 * @file    blackbox.h
 * @brief   Asynchronous circular W25Q64 flight blackbox with SPSC RAM staging & event tagging
 *
 * Architecture:
 *   High-priority 200Hz control loop --[O(1), <15us]--> 1KB SPSC RingBuffer
 *   Low-priority Task_Blackbox (P+1) --[256B page / 4KB circular erase]--> W25Q64 SPI Flash
 */

#ifndef BLACKBOX_H
#define BLACKBOX_H

#include <stdint.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BB_RECORD_MAGIC         0x4242U /* "BB" */
#define BB_RECORD_SIZE          32U     /* Exact 1/8th of a 256B W25Q64 page */
#define BB_RECORDS_PER_PAGE     (256U / BB_RECORD_SIZE)
#define BB_RING_SECTORS         256U    /* 256 * 4KB = 1MB circular flight log (32,768 records) */
#define BB_RING_TOTAL_BYTES     (BB_RING_SECTORS * 4096U)
#define BB_RING_MAX_RECORDS     (BB_RING_TOTAL_BYTES / BB_RECORD_SIZE)

/* Event tag bitmask */
#define BB_FLAG_HIL_MODE        (1U << 0) /* 1 = HIL simulation, 0 = real MPU6050 */
#define BB_FLAG_HIGH_TILT       (1U << 1) /* |angle| > 25 deg */
#define BB_FLAG_HIGH_RATE       (1U << 2) /* |rate|  > 150 deg/s */
#define BB_FLAG_SATURATED       (1U << 3) /* |u_cmd| >= 0.95 */
#define BB_FLAG_FAILSAFE        (1U << 4) /* HIL link failsafe active */

typedef struct __attribute__((packed)) {
    uint16_t magic;      /* 0x4242 */
    uint16_t flags;      /* Event bitmask */
    uint32_t seq;        /* Monotonic record sequence number */
    uint32_t tick_ms;    /* FreeRTOS tick timestamp */
    float    target_deg; /* Reference attitude (deg) */
    float    angle_deg;  /* Measured / filtered attitude (deg) */
    float    rate_dps;   /* Angular rate (deg/s) */
    float    u_cmd;      /* Control command [-1, +1] */
    uint16_t calc_us;    /* DWT measured control step duration (us) */
    uint16_t crc16;      /* CRC16-CCITT over first 30 bytes for power-loss recovery */
} blackbox_record_t;

typedef struct __attribute__((packed)) {
    uint32_t jedec_id;        /* 0xEF4017 for Winbond W25Q64; 0x000000/0xFFFFFF if unconnected */
    uint8_t  flash_present;   /* 1 = valid SPI Flash detected, 0 = graceful standby */
    uint8_t  recording;       /* 1 = recording enabled */
    uint16_t crash_flushes;   /* Number of urgent partial-page Crash Tail Flushes committed */
    uint32_t records_pushed;  /* Total records submitted by high-priority control loop */
    uint32_t records_dropped; /* Records dropped due to RAM staging overflow (target: 0) */
    uint32_t pages_written;   /* 256-byte pages committed to W25Q64 */
    uint32_t sectors_erased;  /* 4KB sectors erased in circular ring */
    uint32_t event_records;   /* Records tagged with HIGH_TILT / HIGH_RATE / SATURATED / FAILSAFE */
    uint32_t write_addr;      /* Current circular byte write offset in W25Q64 */
    uint32_t max_push_us;     /* DWT worst-case RAM push time inside control loop (us) */
    uint32_t max_erase_ms;    /* Longest 4KB sector erase duration observed (ms) */
    uint32_t max_prog_ms;     /* Longest 256B page program duration observed (ms) */
} blackbox_stats_t;

/* Sub-commands carried in PROTO_CMD_DUMP_LOG (0x04) */
#define BB_OP_GET_STATUS        0x00U /* Payload [0x00] -> returns blackbox_stats_t (44B) */
#define BB_OP_DUMP_RANGE        0x01U /* Payload [0x01, start_idx(u32), count(u16)] -> streams records + EOF */
#define BB_OP_CLEAR_LOG         0x02U /* Payload [0x02] -> resets write pointer & erases sector 0 -> 1B ACK */
#define BB_OP_SET_RECORDING     0x03U /* Payload [0x03, enable(u8)] -> start/stop logging -> 1B ACK */

/**
 * @brief  Initialize RAM staging ring buffer, Flash mutex, and bind consumer task handle.
 */
void blackbox_init(TaskHandle_t flush_task);

/**
 * @brief  Probe W25Q64 hardware (called once inside Task_Blackbox after scheduler starts).
 *         Gracefully enters standby (flash_present = 0) if Flash is not wired yet.
 */
bool blackbox_hw_probe(void);

/**
 * @brief  Zero-blocking O(1) push called from 200Hz control/HIL loop (<15us, never touches SPI).
 */
void blackbox_push(float target_deg, float angle_deg, float rate_dps,
                   float u_cmd, uint16_t calc_us, uint16_t base_flags);

/**
 * @brief  Crash Tail Flush: immediately log a FAILSAFE accident record and wake Task_Blackbox
 *         to pad & commit any partial (<256B) tail records in RAM to W25Q64 before power loss.
 */
void blackbox_trigger_crash_flush(uint8_t fault_code, float target_deg,
                                  float angle_deg, float rate_dps);

/**
 * @brief  Low-priority consumer step: flushes full 256B pages from RAM staging buffer to W25Q64.
 */
void blackbox_flush_task_step(void);

/**
 * @brief  Handle PROTO_CMD_DUMP_LOG (0x04) command from protocol.c.
 */
void blackbox_handle_cmd(const uint8_t *payload, uint8_t payload_len);

/**
 * @brief  Copy latest blackbox statistics for g_sys_monitor.
 */
void blackbox_get_stats(blackbox_stats_t *out_stats);

#ifdef __cplusplus
}
#endif

#endif /* BLACKBOX_H */
