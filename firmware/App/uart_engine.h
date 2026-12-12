/**
 * @file    uart_engine.h
 * @brief   USART2 双 DMA 零阻塞异步通信引擎 (RX DMA Circular + IDLE + SPSC RingBuffer, TX DMA Normal)
 */

#ifndef UART_ENGINE_H
#define UART_ENGINE_H

#include <stdint.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t rx_bytes;      /* 累计成功写入 RingBuffer 的字节数 */
    uint32_t rx_drop_bytes; /* 因 RingBuffer 满而丢弃的字节数（目标永远为 0） */
    uint32_t rx_err_count;  /* 硬件 ORE / 帧错误 / 噪声错误触发并自动恢复次数 */
    uint32_t tx_bytes;      /* 累计通过 TX DMA 发送的字节数 */
} uart_engine_stats_t;

/**
 * @brief  初始化串口双 DMA 引擎并启动永不停机的 RX Circular DMA + IDLE 接收
 * @param  rx_notify_task  收到数据时通过 vTaskNotifyGiveFromISR 唤醒的解析任务句柄
 * @return true 初始化并启动成功
 */
bool uart_engine_init(TaskHandle_t rx_notify_task);

/**
 * @brief  查询接收 RingBuffer 中当前待处理字节数
 */
uint32_t uart_engine_rx_available(void);

/**
 * @brief  从接收 RingBuffer 预读数据（不消费，用于协议帧头探测）
 */
uint32_t uart_engine_rx_peek(uint8_t *out, uint32_t len);

/**
 * @brief  从接收 RingBuffer 读取并消费数据
 */
uint32_t uart_engine_rx_read(uint8_t *out, uint32_t len);

/**
 * @brief  通过 USART2_TX DMA 非阻塞发送数据（内部用 Mutex + 完成信号量保护，不占 CPU）
 * @return true 发送已提交/完成；false 参数非法或等待超时
 */
bool uart_engine_send_dma(const uint8_t *data, uint32_t len, TickType_t timeout_ticks);

/**
 * @brief  获取运行统计数据（用于监控 0 丢包与 ORE 恢复次数）
 */
void uart_engine_get_stats(uart_engine_stats_t *out_stats);

/**
 * @brief  在 DMA1_Channel7_IRQHandler 中调用的零空窗极速续发钩子
 * @return true 已在硬件移位期间无缝续发下一块（调用方应直接 return）；false 交回 HAL 正常收尾
 */
bool uart_engine_tx_dma_fast_chain_isr(void);

#ifdef __cplusplus
}
#endif

#endif /* UART_ENGINE_H */
