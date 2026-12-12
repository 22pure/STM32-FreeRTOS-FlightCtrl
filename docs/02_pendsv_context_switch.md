# 02. Cortex-M3 `PendSV` 上下文切换栈帧与 `HardFault` 排查记录

## 1. 双堆栈指针与 `PendSV` 调度机制

- **`MSP`**：复位后及所有异常/中断（Handler Mode）使用。
- **`PSP`**：FreeRTOS 启动调度器后各用户任务（Thread Mode）使用。异常入口硬件存入 `LR` 的 `EXC_RETURN` 决定返回栈：`0xFFFFFFFD` 表示返回 Thread Mode 并使用 `PSP`。
- **延迟切换**：`PendSV` 设为最低中断优先级（15），`SysTick` 或外设 ISR 仅写 `SCB->ICSR` 挂起 `PendSV`，待所有嵌套硬件中断退出后通过尾链统一完成切栈。

## 2. 16 寄存器栈帧布局（高地址 -> 低地址）

```text
高地址
+-------------------------+
| xPSR   (0x61000000)     |  <- 硬件自动压入 PSP (32 B)
| PC     (0x08005762)     |     vTaskDelay+90 (tasks.c:1379)
| LR     (0x0800596f)     |     xTaskResumeAll+271
| R12    (0xa5a5a5a5)     |
| R3     (0xe000ed04)     |     SCB->ICSR
| R2     (0x10000000)     |     PENDSVSET
| R1     (0x20000fd4)     |
| R0     (0x00000000)     |  <- 进入 PendSV_Handler 时 PSP = 0x20000f60
+-------------------------+
| R11    (0xa5a5a5a5)     |  <- stmdb r0!, {r4-r11} 手动压栈 (32 B)
| R10    (0xa5a5a5a5)     |
| R9     (0xa5a5a5a5)     |
| R8     (0xa5a5a5a5)     |
| R7     (0x20000f80)     |
| R6     (0xa5a5a5a5)     |
| R5     (0xa5a5a5a5)     |
| R4     (0xa5a5a5a5)     |  <- pxCurrentTCB->pxTopOfStack = 0x20000f40
+-------------------------+
低地址
```

## 3. 真机 GDB 抓包实测

环境：`STM32F103C8T6` + `ST-LINK_gdbserver 7.14.0` + `arm-none-eabi-gdb 14.3.1`，断点设于 `PendSV_Handler`（`port.c:393`），捕获 `defaultTask` 切向 `IDLE` 的完整过程。

### `PendSV_Handler` 反汇编
```asm
=> 0x08007770 <+0>:  mrs     r0, PSP
   0x08007774 <+4>:  isb     sy
   0x08007778 <+8>:  ldr     r3, [pc, #52]                          ; &pxCurrentTCB
   0x0800777a <+10>: ldr     r2, [r3, #0]                           ; pxCurrentTCB
   0x0800777c <+12>: stmdb   r0!, {r4, r5, r6, r7, r8, r9, r10, r11}
   0x08007780 <+16>: str     r0, [r2, #0]                           ; 保存旧栈顶
   0x08007782 <+18>: push    {r3, lr}
   0x08007784 <+20>: mov.w   r0, #80                                ; 0x50 = 5 << 4 (BASEPRI)
   0x08007788 <+24>: msr     BASEPRI, r0                            ; 屏蔽 5~15 级中断
   0x0800778c <+28>: bl      0x8005b2c <vTaskSwitchContext>
   0x08007790 <+32>: mov.w   r0, #0
   0x08007794 <+36>: msr     BASEPRI, r0
   0x08007798 <+40>: ldmia.w sp!, {r3, lr}
   0x0800779c <+44>: ldr     r1, [r3, #0]
   0x0800779e <+46>: ldr     r0, [r1, #0]                           ; 读取新栈顶
   0x080077a0 <+48>: ldmia.w r0!, {r4, r5, r6, r7, r8, r9, r10, r11}
   0x080077a4 <+52>: msr     PSP, r0
   0x080077a8 <+56>: isb     sy
   0x080077ac <+60>: bx      lr                                     ; EXC_RETURN = 0xFFFFFFFD
```

### 换出任务（`defaultTask`）栈帧
```text
sp = msp = 0x20004fe0, psp = 0x20000f60, lr = 0xfffffffd, xpsr = 0x6100000e (IPSR = 14)

(gdb) x/16xw 0x20000f40
0x20000f40 <ucHeap+388>:  0xa5a5a5a5  0xa5a5a5a5  0xa5a5a5a5  0x20000f80  <- R4..R7
0x20000f50 <ucHeap+404>:  0xa5a5a5a5  0xa5a5a5a5  0xa5a5a5a5  0xa5a5a5a5  <- R8..R11
0x20000f60 <ucHeap+420>:  0x00000000  0x20000fd4  0x10000000  0xe000ed04  <- R0..R3
0x20000f70 <ucHeap+436>:  0xa5a5a5a5  0x0800596f  0x08005762  0x61000000  <- R12, LR, PC, xPSR

(gdb) info symbol 0x08005762  -> vTaskDelay + 90 (tasks.c:1379)
(gdb) info symbol 0x0800596f  -> xTaskResumeAll + 271
```

### 换入任务（`IDLE`）栈帧
```text
pxCurrentTCB->pcTaskName = "IDLE", pxTopOfStack = 0x20000908

(gdb) x/16xw 0x20000908
0x20000908 <Idle_Stack.2+424>:  0xa5a5a5a5  0xa5a5a5a5  0xa5a5a5a5  0x20000948
0x20000918 <Idle_Stack.2+440>:  0xa5a5a5a5  0xa5a5a5a5  0xa5a5a5a5  0xa5a5a5a5
0x20000928 <Idle_Stack.2+456>:  0x00000000  0xa5a5a5a5  0xa5a5a5a5  0x00000000
0x20000938 <Idle_Stack.2+472>:  0xa5a5a5a5  0x08005e6d  0x08005e6c  0x01000000

(gdb) info symbol 0x08005e6c  -> prvIdleTask + 12 (tasks.c:3432)
```

## 4. `HardFault` 定位步骤与栈水位排查记录

定位步骤：
1. 在 `HardFault_Handler` 查看 `LR`：bit 2 为 1 (`0xFFFFFFFD`) 查 `PSP`，为 0 查 `MSP`。
2. 读取对应栈偏移 `+24 B` (`PC`)、`+20 B` (`LR`)，并读取 `SCB->CFSR (0xE000ED28)` 与 `SCB->BFAR (0xE000ED38)`。
3. 使用 `arm-none-eabi-addr2line -e firmware/build/Debug/firmware.elf -f -p <PC>` 反查源码行号。

栈水位排查记录：
- 接入黑匣子协议处理后，通过 SWD 读取 `g_sys_monitor` 发现 `Task_UartParser`（原 `192 words = 768 B`）高水位触底为 `0 words`。
- 原因：`protocol_process_rx()` 局部 `frame[134]` + `protocol_send_frame()` 局部 `tx_buf[134]` + `blackbox_handle_cmd()` 局部 `chunk[96]` 叠加 `-O0` 栈帧与中断压栈逼近 `768 B`。
- 调整各任务配额（`Parser -> 256w`, `Monitor -> 128w`, `Blackbox -> 144w`）后，全部 5 个任务高水位稳定在 `54~148 words (216~592 B)`。
