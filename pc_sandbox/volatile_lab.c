/**
 * @file    volatile_lab.c
 * @brief   STM32 (Cortex-M3) volatile 反汇编对比实验：-O0 vs -O2
 *
 * 编译与反汇编命令（Cortex-M3 Thumb-2 指令集）：
 *   arm-none-eabi-gcc -mcpu=cortex-m3 -mthumb -g -O0 -c pc_sandbox/volatile_lab.c -o pc_sandbox/volatile_O0.o
 *   arm-none-eabi-objdump -d -S pc_sandbox/volatile_O0.o
 *
 *   arm-none-eabi-gcc -mcpu=cortex-m3 -mthumb -g -O2 -c pc_sandbox/volatile_lab.c -o pc_sandbox/volatile_O2.o
 *   arm-none-eabi-objdump -d -S pc_sandbox/volatile_O2.o
 */

#include <stdint.h>

uint8_t          g_rx_flag_normal   = 0;
volatile uint8_t g_rx_flag_volatile = 0;

/* 模拟串口中断置位标志 */
void mock_uart_isr(void)
{
    g_rx_flag_normal   = 1;
    g_rx_flag_volatile = 1;
}

/* 实验 1：不加 volatile */
void wait_without_volatile(void)
{
    while (g_rx_flag_normal == 0) {
        /* 等待中断置位 */
    }
}

/* 实验 2：加上 volatile */
void wait_with_volatile(void)
{
    while (g_rx_flag_volatile == 0) {
        /* 等待中断置位 */
    }
}
