# 03. 系统压测、HIL 闭环、黑匣子与内存预算实测报告

## 1. 测试平台与构建配置

| 参数 | 配置 |
| :--- | :--- |
| MCU | `STM32F103C8T6` (Cortex-M3 @ 72 MHz, 无 FPU, 64 KB Flash, 20 KB SRAM) |
| USB-UART | `CH343P` -> `USART2 (PA2/PA3)`, `921600 bps, 8N1` (理论上限 `90.00 KB/s`) |
| 串口缓冲 | `RX DMA Circular (256 B) + 4 KB SPSC RB`；`2 KB SPSC RB + TX DMA Normal (256 B)` |
| RTOS | FreeRTOS (`CMSIS_V2`, `heap_4`, 1 kHz Tick, `MAX_SYSCALL_PRIO = 5`) |
| 编译器 | `arm-none-eabi-gcc 14.3.1`，以下数据均在 `Debug (-O0)` 构建下采集 |

---

## 2. 921600 bps 百万字节全双工压测调优记录

命令：`python scripts/uart_stress_test.py --port COM3 --baud 921600 --bytes 1000000 --mode frame`
载荷：`1,000,000 B`（19,161 帧，含协议头尾共 `1,114,966 B`）。

| 版本 | 改动 | 丢包数 / 丢包率 | 错码数 | 吞吐率 | 瓶颈定位 |
| :--- | :--- | :---: | :---: | :---: | :--- |
| v1 | RX Circular+IDLE + 1 KB RX RB，每帧单次 TX DMA + 按位 CRC16 | `143,892 B` (`12.9055%`) | `954,185 B` | `62.35 KB/s` | 每帧等任务切换续发 + `-O0` 按位 CRC 慢，MCU 发送速率低于 PC 灌入速率 |
| v2 | 引入 `s_tx_rb` + Flash 256 项 CRC16 查表 | `16,733 B` (`1.5008%`) | `989,268 B` | `70.46 KB/s` | `HAL_UART_Transmit_DMA` 等 `USART_IT_TC` 才续发，每 256 B 块间存在约 `15 us` 空窗 |
| v3 | `DMA1_Channel7_IRQHandler` 接入零空窗续发钩子 (`<2 us` 重装 DMA) | `2,037 B` (`0.1827%`) | `~100K B` | `~88.5 KB/s` | SWD 读 SRAM 显示 `ORE=0` 且 `rx_bytes + rx_drop == 1,114,966`；原因为 12.2 s 满载下约 0.1% 频偏累积叠加 `vTaskDelay(1)` 背压导致 1 KB RX RB 溢出 |
| v4 | 裁剪堆空间扩容至 `4 KB RX + 2 KB TX`，背压改 `taskYIELD()` | `0 B` (`0.0000%`) | `0 B` | `89.13 KB/s` | 达理论物理极限 `99.03%`，`ORE=0`，`valid_frames=19,161`，`crc_errors=0`，`resync_bytes=0` |

v4 终端实测输出：
```text
  总耗时       : 12.22 s
  发送总字节数 : 1,114,966 Bytes
  接收总字节数 : 1,114,966 Bytes
  丢失字节数   : 0 Bytes (0.0000%)
  错码字节数   : 0 Bytes
  实测吞吐率   : 89.13 KB/s
PASS: 0 dropped, 0 mismatch.
```

---

## 3. 姿态滤波同台对比（`scripts/bench_kalman_vs_comp.py`）

在 72 MHz 无 FPU 的 `STM32F103C8T6` (`Debug -O0`) 上注入 200 Hz 含噪加速度（$\sigma=1.2^\circ$）与 `+12.0 deg/s` 陀螺仪温漂零偏阶跃，通过 `DWT->CYCCNT` 同台测得：

| 指标 | 一阶互补滤波 (`alpha=0.98`) | 二状态 1D Kalman (`[angle, bias]`) |
| :--- | :---: | :---: |
| 单轴 DWT 耗时（中位数 / P95） | `5.43 us` / `5.53 us` | `39.93 us` / `43.74 us` (`<0.8%` 200 Hz 周期) |
| `+12.0 deg/s` 温漂稳态静差 | `+2.97 deg` (理论 `2.94 deg`) | `+0.03 deg` |
| 全程 8 s 角度 RMSE | `2.37 deg` | `0.49 deg` |
| 在线零偏估计收敛值 | 无零偏状态 | `+11.94 deg/s` |

综合算力与抗温漂精度，固件主姿态估计器采用二状态 1D 卡尔曼滤波。对比曲线见 [`kalman_vs_complementary.png`](assets/kalman_vs_complementary.png)。

---

## 4. 串口 Lock-Step HIL 闭环控制（`scripts/hil_sim.py`）

被控对象为 250 级四旋翼俯仰刚体模型（$J=0.005\text{ kg}\cdot\text{m}^2$，15 ms 电机滞后，阶跃 `0 -> 30 -> 0 deg` + `0.045~0.115 N·m` 侧风阵风）。对比曲线见 [`hil_closed_loop_result.png`](assets/hil_closed_loop_result.png)。

| 指标 | Baseline (纯 P) | Tuned (串级 PID) |
| :--- | :---: | :---: |
| 阶跃超调量 (`0 -> 30 deg`) | `0.14 %` | `0.00 %` |
| 强阵风峰值偏离 | `5.72 deg` | `3.37 deg` |
| 持续侧风稳态静差 | `2.83 deg` | `0.08 deg` |
| STM32 DWT 单拍耗时 (均值 / 峰值) | `38.6 / 88 us` | `42.6 / 96 us` |
| 串口双向闭环 RTT (均值 / 峰值) | `1.07 / 1.71 ms` | `1.08 / 1.68 ms` |
| 2,400 帧 HIL 校验与安全拦截 | 2,400 / 2,400 (0 丢包，0 CRC 错) | 未解锁 `u=0.00`、负增益拒绝、500 ms 断链与 `>55 deg` 翻车锁存均 PASS |

调度抢占优化记录：首轮 HIL 实测 DWT 峰值曾达 `631 us`，定位为高优先级 `Task_ImuCtrl (P+4)` 在 HIL 模式下仍执行 `526 us` 物理 I2C1 轮询并抢占了 `Task_UartParser (P+3)`；改为 HIL 模式下跳过冗余 I2C 轮询、仅保留 200 Hz Failsafe 检查后，峰值耗时降至 `96 us`。

---

## 5. W25Q64 异步黑匣子并发与断电恢复实测

### 并发擦写抖动（`JEDEC ID = 0xEF4017`）

| 测试场景 | 控制环 DWT (均值 / 峰值) | RAM Push 峰值 | 4 KB 擦除 / 256 B 编程 | 落盘结果 |
| :--- | :---: | :---: | :---: | :--- |
| 未插 Flash 待命基线 | `42.6 / 96 us` | `0 us` | — | — |
| 200 Hz 真实 MPU6050 连续运行 | `526 us` / 5 ms | `43 us` | `36 ms` / `4 ms` | 推入 `12,144` 条，丢弃 `0` 条 (`0.00%`)，擦除 `95` 扇区 (`380 KB`) |
| `~920 Hz` 超实时 HIL + Flash 擦写并发 | `43.0 / 95 us` | `97 us` | `36 ms` / `5 ms` | 1.17 s 导出 `2,384` 条 (`bad_crc=0`)；因 4.6x 超实时下 36 ms 擦除涌入 33 条略超 32 条 (1 KB) 缓冲，溢出 9 条 |

### 事故残页刷盘与硬复位恢复（`scripts/test_crash_replay.py`）
- 在非整页步数 `k = 115 (mod 8 = 3)` 注入阵风使倾角达到 `56.13 deg` (`> 55 deg`)，MCU 立即置 `u_cmd = 0.0` 并通过 `Crash Tail Flush` 用 `0xFF` 补齐半页落盘（`write_addr = 0x000F00`, `pages = 15`, `crash_flushes = 1`）。
- 经 ST-Link 执行硬件复位重启后，开机 256 扇区头扫描自动恢复 `write_addr = 0x000F00`，导出 `117` 条记录（`bad_crc = 0`）并完整保留翻车末帧（`seq=116, angle=56.133 deg, u_cmd=0.0`）。回放曲线见 [`fault_blackbox_replay.png`](assets/fault_blackbox_replay.png)。

---

## 6. 20 KB SRAM 预算与 5 任务栈水位

静态分配总计 `20,000 / 20,480 B` (`97.66%`)，Flash `52,884 / 65,536 B` (`Debug -O0`)：

| 区块 | 大小 (Bytes) | 说明 |
| :--- | :---: | :--- |
| `ucHeap` (FreeRTOS `heap_4`) | `5,632 B` | 5 个用户任务 + `defaultTask` 栈/TCB/Mutex（实测剩余 `736 B`） |
| `s_rx_rb_mem` + `s_dma_rx_buf` | `4,352 B` | 4 KB RX SPSC 缓冲 + 256 B Circular DMA 缓冲 |
| `s_tx_rb_mem` + `s_dma_tx_buf` | `2,304 B` | 2 KB TX SPSC 缓冲 + 256 B Normal DMA 缓冲 |
| `Timer_Stack` + `Idle_Stack` + 静态控制块 | `1,960 B` | FreeRTOS 静态 Idle / Software Timer |
| `._user_heap_stack` | `1,540 B` | 中断主栈 `MSP (1,024 B)` + C 最小堆 `512 B` |
| `s_bb_rb_mem` + `s_page_buf` | `1,280 B` | 1 KB 黑匣子 SPSC 缓冲 + 256 B Flash 页缓冲 |
| `pxReadyTasksLists` | `1,120 B` | CMSIS_V2 就绪链表数组 |
| HAL 句柄 / 状态结构 / newlib | `1,812 B` | `huart2/hi2c1/htim3/hdma`、`s_att`、`g_sys_monitor` 等 |

FreeRTOS 5 任务栈高水位（`uxTaskGetStackHighWaterMark`）：

| 任务 | 优先级 | 分配栈 (Words / Bytes) | 最小剩余高水位 | 峰值使用率 |
| :--- | :---: | :---: | :---: | :---: |
| `Task_ImuCtrl` | `IDLE + 4` | `256 w` (`1,024 B`) | `148 w` (`592 B`) | `42.2%` |
| `Task_UartParser` | `IDLE + 3` | `256 w` (`1,024 B`) | `54 w` (`216 B`) | `78.9%` |
| `Task_LedHeartbeat` | `IDLE + 2` | `96 w` (`384 B`) | `63 w` (`252 B`) | `34.4%` |
| `Task_Blackbox` | `IDLE + 1` | `144 w` (`576 B`) | `101 w` (`404 B`) | `29.9%` |
| `Task_Monitor` | `IDLE + 1` | `128 w` (`512 B`) | `58 w` (`232 B`) | `54.7%` |
