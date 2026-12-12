/**
 * @file    test_ring_buffer.c
 * @brief   `ring_buffer` 6 关自动化单元测试套件（从基础边界到 1,000,000 字节随机分片压测）
 */

#include "ring_buffer.h"
#include <stdio.h>
#include <string.h>

#define TEST_CHECK(cond, msg)                                                       \
    do {                                                                            \
        if (!(cond)) {                                                              \
            printf("  [FAIL] Line %d: %s\n", __LINE__, (msg));                      \
            return false;                                                           \
        }                                                                           \
    } while (0)

/* 关卡 1：初始化校验与 2 的幂次判定 */
static bool test_stage1_init_and_pow2(void)
{
    uint8_t raw[16];
    ring_buffer_t rb;

    TEST_CHECK(!rb_is_power_of_two(0), "0 should not be power of two");
    TEST_CHECK(!rb_is_power_of_two(1), "1 is rejected (capacity must be >= 2)");
    TEST_CHECK(rb_is_power_of_two(2), "2 should be power of two");
    TEST_CHECK(!rb_is_power_of_two(15), "15 should not be power of two");
    TEST_CHECK(rb_is_power_of_two(16), "16 should be power of two");
    TEST_CHECK(rb_is_power_of_two(2048), "2048 should be power of two");

    TEST_CHECK(!rb_init(NULL, raw, 16), "NULL rb must fail");
    TEST_CHECK(!rb_init(&rb, NULL, 16), "NULL buf must fail");
    TEST_CHECK(!rb_init(&rb, raw, 10), "Non-power-of-two capacity 10 must fail");
    TEST_CHECK(rb_init(&rb, raw, 16), "Valid capacity 16 must succeed");

    TEST_CHECK(rb_used(&rb) == 0, "Initial used should be 0");
    TEST_CHECK(rb_free(&rb) == 16, "Initial free should be 16");
    TEST_CHECK(rb_is_empty(&rb), "Initial buffer should be empty");
    TEST_CHECK(!rb_is_full(&rb), "Initial buffer should not be full");
    return true;
}

/* 关卡 2：单字节读写与 100% 满容量测试（不浪费 1 格） */
static bool test_stage2_single_byte_full_empty(void)
{
    uint8_t raw[8];
    ring_buffer_t rb;
    uint8_t out = 0;

    TEST_CHECK(rb_init(&rb, raw, 8), "Init capacity 8");
    TEST_CHECK(!rb_get_byte(&rb, &out), "Get from empty should fail");

    for (uint8_t i = 0; i < 8; i++) {
        TEST_CHECK(rb_put_byte(&rb, (uint8_t)(0xA0 + i)), "Put byte up to full capacity 8");
    }
    TEST_CHECK(rb_is_full(&rb), "Buffer should be 100% full at 8 bytes");
    TEST_CHECK(rb_used(&rb) == 8 && rb_free(&rb) == 0, "Used=8, Free=0");
    TEST_CHECK(!rb_put_byte(&rb, 0xFF), "9th byte must be rejected when full");

    for (uint8_t i = 0; i < 8; i++) {
        TEST_CHECK(rb_get_byte(&rb, &out), "Get byte back");
        TEST_CHECK(out == (uint8_t)(0xA0 + i), "Byte FIFO order check");
    }
    TEST_CHECK(rb_is_empty(&rb), "Buffer should be empty again");
    return true;
}

/* 关卡 3：跨物理数组末尾回绕（Wrap-around）批量读写 */
static bool test_stage3_wrap_around_bulk(void)
{
    uint8_t raw[8];
    ring_buffer_t rb;
    const uint8_t first6[6] = {1, 2, 3, 4, 5, 6};
    const uint8_t wrap6[6]  = {11, 12, 13, 14, 15, 16};
    uint8_t out[8]          = {0};

    TEST_CHECK(rb_init(&rb, raw, 8), "Init capacity 8");
    TEST_CHECK(rb_write(&rb, first6, 6) == 6, "Write 6 bytes [0..5]");
    TEST_CHECK(rb_read(&rb, out, 4) == 4, "Read 4 bytes -> read_idx=4, write_idx=6, free=6");

    /* 此时物理写位置在 6，剩余空间 6：写入 6 字节会跨越 [6..7] 并回绕到 [0..3] */
    TEST_CHECK(rb_write(&rb, wrap6, 6) == 6, "Wrap-around write 6 bytes across end");
    TEST_CHECK(rb_is_full(&rb), "Buffer full after wrap-around write");

    /* 期望读出剩余的 {5, 6} + 新写入的 {11, 12, 13, 14, 15, 16} */
    const uint8_t expected[8] = {5, 6, 11, 12, 13, 14, 15, 16};
    TEST_CHECK(rb_read(&rb, out, 8) == 8, "Wrap-around read all 8 bytes");
    TEST_CHECK(memcmp(out, expected, 8) == 0, "Wrap-around payload matches expected");
    return true;
}

/* 关卡 4：rb_peek 预读不消费测试（模拟串口协议帧头探测） */
static bool test_stage4_peek_without_consume(void)
{
    uint8_t raw[16];
    ring_buffer_t rb;
    const uint8_t frame[5] = {0xAA, 0x55, 0x01, 0x99, 0xE7};
    uint8_t header[2]      = {0};
    uint8_t full[5]        = {0};

    TEST_CHECK(rb_init(&rb, raw, 16), "Init capacity 16");
    TEST_CHECK(rb_write(&rb, frame, 5) == 5, "Write 5-byte frame");
    TEST_CHECK(rb_peek(&rb, header, 2) == 2, "Peek 2-byte frame header");
    TEST_CHECK(header[0] == 0xAA && header[1] == 0x55, "Header bytes 0xAA 0x55");
    TEST_CHECK(rb_used(&rb) == 5, "rb_peek must NOT advance read_idx");

    TEST_CHECK(rb_read(&rb, full, 5) == 5, "Read entire 5-byte frame");
    TEST_CHECK(memcmp(full, frame, 5) == 0, "Full frame matches");
    TEST_CHECK(rb_is_empty(&rb), "Empty after actual read");
    return true;
}

/* 关卡 5：uint32_t 索引跨越 0xFFFFFFFF 自然溢出回绕安全性验证 */
static bool test_stage5_uint32_index_overflow(void)
{
    uint8_t raw[8];
    ring_buffer_t rb;
    const uint8_t payload[6] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x60};
    uint8_t out[6]           = {0};

    TEST_CHECK(rb_init(&rb, raw, 8), "Init capacity 8");
    /* 人为将读写索引拨到接近 uint32_t 最大值 0xFFFFFFFF 的位置（保持相等代表空） */
    rb.write_idx = 0xFFFFFFFCU;
    rb.read_idx  = 0xFFFFFFFCU;

    /* 写入 6 字节后，write_idx 会自然溢出变为 0x00000002U */
    TEST_CHECK(rb_write(&rb, payload, 6) == 6, "Write across uint32_t 0xFFFFFFFF boundary");
    TEST_CHECK(rb.write_idx == 0x00000002U, "write_idx naturally wraps to 2");
    TEST_CHECK(rb_used(&rb) == 6, "Unsigned subtraction 2 - 0xFFFFFFFC == 6 still holds!");
    TEST_CHECK(rb_read(&rb, out, 6) == 6, "Read across uint32_t overflow boundary");
    TEST_CHECK(memcmp(out, payload, 6) == 0, "Overflow boundary data integrity");
    TEST_CHECK(rb.read_idx == 0x00000002U && rb_is_empty(&rb), "Both indices wrapped cleanly");
    return true;
}

/* 简单确定性伪随机数生成器 (xorshift32)，用于构造可复现的百万字节压测流 */
static uint32_t xorshift32(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

/* 关卡 6：1,000,000 字节随机分片吞吐压力测试（模拟 DMA 不定长突发接收） */
static bool test_stage6_million_bytes_stress(void)
{
    enum { TOTAL_BYTES = 1000000U, RB_CAP = 512U, MAX_CHUNK = 64U };
    uint8_t raw[RB_CAP];
    ring_buffer_t rb;
    uint8_t tx_chunk[MAX_CHUNK];
    uint8_t rx_chunk[MAX_CHUNK];

    TEST_CHECK(rb_init(&rb, raw, RB_CAP), "Init 512-byte ring buffer");

    uint32_t rng_len = 0x12345678U;
    uint32_t tx_seq  = 0;
    uint32_t rx_seq  = 0;

    while (rx_seq < TOTAL_BYTES) {
        /* 随机突发写入 1 ~ 64 字节 */
        if (tx_seq < TOTAL_BYTES && !rb_is_full(&rb)) {
            uint32_t want_w = (xorshift32(&rng_len) % MAX_CHUNK) + 1U;
            if (tx_seq + want_w > TOTAL_BYTES) {
                want_w = TOTAL_BYTES - tx_seq;
            }
            for (uint32_t i = 0; i < want_w; i++) {
                tx_chunk[i] = (uint8_t)((tx_seq + i) * 131U + 17U);
            }
            uint32_t written = rb_write(&rb, tx_chunk, want_w);
            tx_seq += written;
        }

        /* 随机分片读取 1 ~ 64 字节并逐字节校验 */
        if (!rb_is_empty(&rb)) {
            uint32_t want_r = (xorshift32(&rng_len) % MAX_CHUNK) + 1U;
            uint32_t got    = rb_read(&rb, rx_chunk, want_r);
            for (uint32_t i = 0; i < got; i++) {
                uint8_t expected = (uint8_t)((rx_seq + i) * 131U + 17U);
                if (rx_chunk[i] != expected) {
                    printf("  [FAIL] Byte mismatch at offset %u: got 0x%02X, expected 0x%02X\n",
                           rx_seq + i, rx_chunk[i], expected);
                    return false;
                }
            }
            rx_seq += got;
        }
    }

    TEST_CHECK(tx_seq == TOTAL_BYTES && rx_seq == TOTAL_BYTES, "All 1,000,000 bytes transferred");
    TEST_CHECK(rb_is_empty(&rb), "Buffer completely drained at end");
    return true;
}

int main(void)
{
    typedef struct {
        const char *name;
        bool (*fn)(void);
    } stage_t;

    const stage_t stages[] = {
        {"Stage 1: Init & Power-of-Two Check",          test_stage1_init_and_pow2},
        {"Stage 2: Single-Byte & 100% Full Capacity",   test_stage2_single_byte_full_empty},
        {"Stage 3: Wrap-Around Bulk Write/Read",        test_stage3_wrap_around_bulk},
        {"Stage 4: Non-Destructive Peek",               test_stage4_peek_without_consume},
        {"Stage 5: uint32_t Index Overflow Safety",     test_stage5_uint32_index_overflow},
        {"Stage 6: 1,000,000 Bytes Random Stress Test", test_stage6_million_bytes_stress},
    };

    const size_t total = sizeof(stages) / sizeof(stages[0]);
    size_t passed      = 0;

    printf("====================================================\n");
    printf("  STM32 RTOS Lab - SPSC RingBuffer Unit Test Suite  \n");
    printf("====================================================\n");

    for (size_t i = 0; i < total; i++) {
        printf("[RUN ] %s\n", stages[i].name);
        if (stages[i].fn()) {
            printf("[PASS] %s\n\n", stages[i].name);
            passed++;
        } else {
            printf("\n>>> 停在第 %zu 关！请打开 pc_sandbox/ring_buffer.c 完成对应 TODO 后重跑 <<<\n", i + 1);
            return 1;
        }
    }

    printf("🎉 恭喜！全部 %zu/%zu 关通过（含 1,000,000 字节随机分片零差错压测）！\n", passed, total);
    printf("板子一到，这份 ring_buffer.c/.h 即可直接复制到 firmware/ 上板服役！\n");
    return 0;
}
