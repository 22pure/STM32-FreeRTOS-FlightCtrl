# 01. `volatile`、编译器优化与 Cortex-M3 内存屏障记录

使用 `arm-none-eabi-gcc 14.3.1` (`-mcpu=cortex-m3 -mthumb`) 对 [`pc_sandbox/volatile_lab.c`](../pc_sandbox/volatile_lab.c) 分别在 `-O0` 与 `-O2` 下编译，通过 `arm-none-eabi-objdump -d -S` 对比中断标志位轮询的反汇编差异。

## 1. `-O2` 反汇编对比

### 不加 `volatile`
```armasm
00000010 <wait_without_volatile>:
  10: 4b02  ldr   r3, [pc, #8]   @ 取 g_rx_flag_normal 地址
  12: 781b  ldrb  r3, [r3, #0]   @ 仅在循环外读一次 SRAM
  14: b103  cbz   r3, 18         @ 为 0 则跳转到 18
  16: 4770  bx    lr
  18: e7fe  b.n   18             @ 原地死循环，不再重新读内存
```

### 加上 `volatile`
```armasm
00000020 <wait_with_volatile>:
  20: 4a02  ldr   r2, [pc, #8]   @ 地址只取一次
  22: 7853  ldrb  r3, [r2, #1]   @ 每次循环重新从 SRAM 读取 1 字节
  24: 2b00  cmp   r3, #0
  26: d0fc  beq.n 22
  28: 4770  bx    lr
```

结论：`-O0` 下每次循环都读内存，因此 Debug 正常；开启 `-O2` 且未加 `volatile` 时，编译器将 `ldrb` 提到循环外，若首次读到 0 则退化为 `b.n 18` 死循环。

## 2. 原子性与内存屏障边界

1. **`volatile` 不保证原子性**：Cortex-M3 上 `count++` 为 `LDR -> ADDS -> STR` 三条指令，非原子操作。
2. **SPSC `ring_buffer` 无锁安全条件**：
   - 生产者（ISR）只写 `write_idx` 与空槽位，只读 `read_idx`；消费者（任务）只写 `read_idx`，只读 `write_idx`。
   - 写路径必须先完成 `memcpy` 再更新 `write_idx`，读路径先完成 `memcpy` 再更新 `read_idx`，中间通过 `__DMB()` / 编译器屏障防止重排。
   - Cortex-M3 上 32 位自然对齐的 `LDR`/`STR` 单次读写不可分割。
3. **屏障选型**：
   - `"" ::: "memory"`：仅阻止编译器重排（零指令开销）。
   - `__DMB()`：确保屏障前的数据访存先落到总线（用于 SPSC 索引更新、DMA 缓冲准备完成后启动 DMA）。
   - `__DSB()` / `__ISB()`：等待总线/系统寄存器写入完成并冲刷流水线（用于修改 `SCB->VTOR`、切栈或进入低功耗前）。
