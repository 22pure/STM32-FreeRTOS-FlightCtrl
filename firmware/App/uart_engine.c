/**
 * @file    uart_engine.c
 * @brief   USART2 双 DMA + 双 SPSC 无锁 RingBuffer (RX + TX) 高速零丢包通信引擎
 */

#include "uart_engine.h"
#include "ring_buffer.h"
#include "semphr.h"
#include "usart.h"
#include <string.h>

/* 4KB RX + 2KB TX SPSC ring buffers to absorb continuous 921600bps bursts */
#define DMA_RX_BUF_SIZE   256U   /* Hardware Circular DMA RX buffer */
#define RX_RB_SIZE        4096U  /* RX SPSC RingBuffer (2^12) */
#define TX_RB_SIZE        2048U  /* TX SPSC RingBuffer (2^11) */
#define DMA_TX_BUF_SIZE   256U   /* TX DMA transfer chunk size */

static uint8_t s_dma_rx_buf[DMA_RX_BUF_SIZE];
static uint8_t s_rx_rb_mem[RX_RB_SIZE];
static uint8_t s_tx_rb_mem[TX_RB_SIZE];
static uint8_t s_dma_tx_buf[DMA_TX_BUF_SIZE];

static ring_buffer_t     s_rx_rb;
static ring_buffer_t     s_tx_rb;
static volatile uint16_t s_dma_old_pos = 0U;
static volatile bool     s_tx_busy     = false;

static TaskHandle_t      s_rx_task     = NULL;
static SemaphoreHandle_t s_tx_mutex    = NULL;

static volatile uart_engine_stats_t s_stats = {0};

/* 内部辅助：将一段 DMA 收到的数据压入无锁 RX RingBuffer 并更新统计 */
static inline void push_rx_chunk_from_isr(const uint8_t *ptr, uint32_t len)
{
    if (len == 0U) {
        return;
    }
    uint32_t written = rb_write(&s_rx_rb, ptr, len);
    s_stats.rx_bytes += written;
    if (written < len) {
        s_stats.rx_drop_bytes += (len - written);
    }
}

/* 内部辅助：如果 TX DMA 空闲且 s_tx_rb 里有货，立刻拉起一整块 DMA 发送（必须在临界区或 ISR 中调用） */
static void start_next_tx_dma_locked(void)
{
    uint32_t n = rb_read(&s_tx_rb, s_dma_tx_buf, DMA_TX_BUF_SIZE);
    if (n > 0U) {
        s_tx_busy = true;
        if (HAL_UART_Transmit_DMA(&huart2, s_dma_tx_buf, (uint16_t)n) == HAL_OK) {
            s_stats.tx_bytes += n;
        } else {
            s_tx_busy = false;
        }
    } else {
        s_tx_busy = false;
    }
}

bool uart_engine_init(TaskHandle_t rx_notify_task)
{
    if (!rb_init(&s_rx_rb, s_rx_rb_mem, RX_RB_SIZE)) {
        return false;
    }
    if (!rb_init(&s_tx_rb, s_tx_rb_mem, TX_RB_SIZE)) {
        return false;
    }

    s_rx_task     = rx_notify_task;
    s_dma_old_pos = 0U;
    s_tx_busy     = false;
    memset((void *)&s_stats, 0, sizeof(s_stats));

    if (s_tx_mutex == NULL) {
        s_tx_mutex = xSemaphoreCreateMutex();
    }
    if (s_tx_mutex == NULL) {
        return false;
    }

    /* 只启动一次：DMA_CIRCULAR 模式下硬件永不停车，HT/TC/IDLE 统一进入 RxEventCallback */
    return (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, s_dma_rx_buf, DMA_RX_BUF_SIZE) == HAL_OK);
}

uint32_t uart_engine_rx_available(void)
{
    return rb_used(&s_rx_rb);
}

uint32_t uart_engine_rx_peek(uint8_t *out, uint32_t len)
{
    return rb_peek(&s_rx_rb, out, len);
}

uint32_t uart_engine_rx_read(uint8_t *out, uint32_t len)
{
    return rb_read(&s_rx_rb, out, len);
}

bool uart_engine_send_dma(const uint8_t *data, uint32_t len, TickType_t timeout_ticks)
{
    if (data == NULL || len == 0U || s_tx_mutex == NULL) {
        return false;
    }

    TickType_t start_tick = xTaskGetTickCount();

    /* 1. 拿互斥锁，保护 s_tx_rb 单生产者写入不交叉 */
    if (xSemaphoreTake(s_tx_mutex, timeout_ticks) != pdTRUE) {
        return false;
    }

    uint32_t offset = 0U;
    bool ok = true;

    while (offset < len) {
        uint32_t written = rb_write(&s_tx_rb, data + offset, len - offset);
        offset += written;

        /* 2. 在极短临界区内检查并触发 TX DMA（消除与 TxCpltCallback 的竞争） */
        taskENTER_CRITICAL();
        if (!s_tx_busy) {
            start_next_tx_dma_locked();
        }
        taskEXIT_CRITICAL();

        /* 3. 若 TX RingBuffer 暂时写满，立刻让出时间片等待腾出空位（避免 1ms 粗粒度休眠） */
        if (offset < len) {
            if ((xTaskGetTickCount() - start_tick) >= timeout_ticks) {
                ok = false;
                break;
            }
            taskYIELD();
        }
    }

    xSemaphoreGive(s_tx_mutex);
    return ok;
}

void uart_engine_get_stats(uart_engine_stats_t *out_stats)
{
    if (out_stats == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    *out_stats = s_stats;
    taskEXIT_CRITICAL();
}

/* ============================================================================
 *  HAL 中断回调函数（运行在 NVIC 优先级 5 的中断上下文中，可安全调用 FromISR！）
 * ============================================================================ */

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance != USART2) {
        return;
    }

    uint16_t new_pos = Size;
    uint16_t old_pos = s_dma_old_pos;

    if (new_pos != old_pos) {
        if (new_pos > old_pos) {
            push_rx_chunk_from_isr(&s_dma_rx_buf[old_pos], (uint32_t)(new_pos - old_pos));
        } else {
            push_rx_chunk_from_isr(&s_dma_rx_buf[old_pos], (uint32_t)(DMA_RX_BUF_SIZE - old_pos));
            push_rx_chunk_from_isr(&s_dma_rx_buf[0], (uint32_t)new_pos);
        }

        s_dma_old_pos = (new_pos >= DMA_RX_BUF_SIZE) ? 0U : new_pos;

        if (s_rx_task != NULL) {
            BaseType_t woken = pdFALSE;
            vTaskNotifyGiveFromISR(s_rx_task, &woken);
            portYIELD_FROM_ISR(woken);
        }
    }
}

/**
 * @brief  TX DMA 发送完成中断回调：直接在 ISR 内无缝续发下一块数据（~2us 间隔，拉满 921600 线速！）
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART2) {
        return;
    }
    start_next_tx_dma_locked();
}

bool uart_engine_tx_dma_fast_chain_isr(void)
{
    uint32_t isr = DMA1->ISR;
    /* 仅处理正常的传输完成中断，且无传输错误 */
    if (((isr & DMA_ISR_TCIF7) != 0U) &&
        ((isr & DMA_ISR_TEIF7) == 0U) &&
        ((DMA1_Channel7->CCR & DMA_CCR_TCIE) != 0U)) {
        if (rb_used(&s_tx_rb) > 0U) {
            /* 趁最后一字节仍在移位寄存器中发送（10.8us 窗口），<2us 无缝重装下一块 DMA！ */
            DMA1->IFCR = (DMA_IFCR_CTCIF7 | DMA_IFCR_CHTIF7);
            DMA1_Channel7->CCR &= ~DMA_CCR_EN;

            uint32_t n = rb_read(&s_tx_rb, s_dma_tx_buf, DMA_TX_BUF_SIZE);
            DMA1_Channel7->CNDTR = n;
            DMA1_Channel7->CMAR  = (uint32_t)s_dma_tx_buf;
            DMA1_Channel7->CCR  |= DMA_CCR_EN;

            s_stats.tx_bytes += n;
            return true;
        }
    }
    return false;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART2) {
        return;
    }

    s_stats.rx_err_count++;
    __HAL_UART_CLEAR_OREFLAG(huart);//硬件溢出错误：串口 1 字节小信箱里旧货还没被搬走，新字节又冲进来盖掉了
    __HAL_UART_CLEAR_FEFLAG(huart);//帧错误：没收到正常的停止位（热插拔串口线、波特率瞬间抖动常见）
    __HAL_UART_CLEAR_NEFLAG(huart);//噪声错误：信号线上有毛刺干扰

    s_dma_old_pos = 0U;
    (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart2, s_dma_rx_buf, DMA_RX_BUF_SIZE);
}
