/**
 * @file    ring_buffer.h
 * @brief   工业级 SPSC (单生产者-单消费者) 无锁环形缓冲区接口 (Linux kfifo 设计思想)
 *
 * 【核心设计亮点 —— 面试必讲】
 * 1. 容量强制为 2 的幂次 (2^N)，利用位与运算 `idx & (capacity - 1)` 替代耗时的 `%` 取模指令。
 * 2. `write_idx` 与 `read_idx` 采用无符号 32 位整数单调递增（写入/读取时直接 `+= len`，不急着截断回绕），
 *    仅在寻址底层数组槽位时做 `& mask`：
 *    - 已用字节数 `used = write_idx - read_idx`
 *    - 判空条件：`write_idx == read_idx` (即 used == 0)
 *    - 判满条件：`(write_idx - read_idx) == capacity`
 *    优势：100% 利用全部数组空间（无需浪费 1 字节区分满/空），且即便 `uint32_t` 溢出回绕，
 *    无符号减法补码运算依然严格成立！
 * 3. 单生产者（如 UART/DMA ISR）只写 `write_idx`，单消费者（如 FreeRTOS 解析任务）只写 `read_idx`，
 *    配合正确的读写先后顺序与内存屏障，天然无需关中断加锁！
 */

#ifndef RING_BUFFER_H
#define RING_BUFFER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t          *buf;        /**< 外部传入的底层静态字节数组（嵌入式避免 malloc 碎片） */
    uint32_t          capacity;   /**< 缓冲区总容量，必须为 >= 2 且是 2 的幂次 */
    uint32_t          mask;       /**< 掩码 = capacity - 1，用于快速位与寻址 */
    volatile uint32_t write_idx;  /**< 单调递增写索引（仅生产者修改） */
    volatile uint32_t read_idx;   /**< 单调递增读索引（仅消费者修改） */
} ring_buffer_t;

/**
 * @brief  判断一个无符号整数是否为 2 的幂次 (且 >= 2)
 * @note   经典位运算母题：(x >= 2) && ((x & (x - 1)) == 0)
 */
bool rb_is_power_of_two(uint32_t n);

/**
 * @brief  初始化环形缓冲区
 * @param  rb       环形缓冲区控制块指针
 * @param  buf      外部提供的字节数组首地址
 * @param  capacity 数组容量（必须为 >= 2 的 2 的幂次，如 64, 256, 1024, 2048）
 * @return true 初始化成功；false 参数非法（空指针或非 2 的幂次）
 */
bool rb_init(ring_buffer_t *rb, uint8_t *buf, uint32_t capacity);

/**
 * @brief  清空复位缓冲区（注意：仅在无并发读写时调用）
 */
void rb_reset(ring_buffer_t *rb);

/**
 * @brief  获取当前可读（已存储）字节数
 */
uint32_t rb_used(const ring_buffer_t *rb);

/**
 * @brief  获取当前剩余可写字节数
 */
uint32_t rb_free(const ring_buffer_t *rb);

/**
 * @brief  判断缓冲区是否为空
 */
bool rb_is_empty(const ring_buffer_t *rb);

/**
 * @brief  判断缓冲区是否已满
 */
bool rb_is_full(const ring_buffer_t *rb);

/**
 * @brief  写入单个字节
 * @return true 写入成功；false 缓冲区已满
 */
bool rb_put_byte(ring_buffer_t *rb, uint8_t data);

/**
 * @brief  读取单个字节
 * @return true 读取成功；false 缓冲区为空
 */
bool rb_get_byte(ring_buffer_t *rb, uint8_t *out_data);

/**
 * @brief  批量写入数据（若剩余空间不足 len，则尽可能写入能放下的部分）
 * @param  rb   环形缓冲区指针
 * @param  data 待写入源数据指针
 * @param  len  期望写入字节数
 * @return 实际成功写入的字节数
 */
uint32_t rb_write(ring_buffer_t *rb, const uint8_t *data, uint32_t len);

/**
 * @brief  批量读取并消费数据（移动 read_idx）
 * @param  rb  环形缓冲区指针
 * @param  out 接收缓冲区指针
 * @param  len 期望读取的最大字节数
 * @return 实际读取的字节数
 */
uint32_t rb_read(ring_buffer_t *rb, uint8_t *out, uint32_t len);

/**
 * @brief  偷看（预读）数据但不消费（不移动 read_idx，用于协议栈探测帧头与帧长）
 * @param  rb  环形缓冲区指针
 * @param  out 接收缓冲区指针
 * @param  len 期望预读的最大字节数
 * @return 实际预读到的字节数
 */
uint32_t rb_peek(const ring_buffer_t *rb, uint8_t *out, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* RING_BUFFER_H */
