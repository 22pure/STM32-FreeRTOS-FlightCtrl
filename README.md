# STM32-FreeRTOS-FlightCtrl

STM32F103C8T6 (72 MHz Cortex-M3, 64 KB Flash, 20 KB SRAM) + FreeRTOS 实时姿态感知、串口 HIL 闭环飞控与异步黑匣子固件。

项目包含板端固件（`firmware/`）、PC 端无锁缓冲单测（`pc_sandbox/`）与自动化验证/HIL 仿真脚本（`scripts/`）。所有数据均在真机 `Debug (-O0)` 构建下实测获得。

## 硬件连接

主控为 `STM32F103C8T6`，板载 `CH343P` USB 转串口与共阴极 RGB LED：

| 外设 | 接口 / 引脚 | 说明 |
| :--- | :--- | :--- |
| USB-UART (`CH343P`) | `USART2` (`PA2` TX, `PA3` RX) | 921600 bps 8N1，`DMA1_CH6` (RX Circular) + `DMA1_CH7` (TX Normal) |
| `MPU6050` (6 轴 IMU) | `I2C1` (`PB6` SCL, `PB7` SDA) | 400 kHz Fast Mode，7-bit 地址 `0x68`，含 9 脉冲总线恢复 |
| `W25Q64` (8 MB Flash) | 软件 SPI (`PB1` CS, `PB3` SCK, `PA15` MOSI, `PA12` MISO) | 3.3V，释放 JTAG 保留 SWD，未接线时静默待命 |
| 状态指示 RGB | `PA6` (蓝), `PA7` (绿), `PB0` (红) | 蓝 5Hz 校准 / 绿 1Hz 上锁 / 绿常亮运行 / 红 5Hz 故障锁存 |

## 软件结构与任务划分

FreeRTOS (`CMSIS_V2`, `heap_4`, 1 kHz Tick, `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5`) 下划分 5 个任务：

| 任务 | 优先级 | 栈深度 (Words) | 职责 |
| :--- | :---: | :---: | :--- |
| `Task_ImuCtrl` | `IDLE + 4` | 256 | 200 Hz (`vTaskDelayUntil`) 读取 MPU6050、二状态 1D 卡尔曼姿态解算、安全监控与 Failsafe 守护 |
| `Task_UartParser` | `IDLE + 3` | 256 | 由 DMA+IDLE `vTaskNotifyGiveFromISR` 唤醒，解包 CRC16 协议帧、执行 HIL 串级 PID 控制步进 |
| `Task_LedHeartbeat` | `IDLE + 2` | 96 | 20 Hz 刷新 RGB 状态机灯语 |
| `Task_Blackbox` | `IDLE + 1` | 144 | 后台 256 B 页写入与 4 KB 环形擦除（`vTaskDelay(1)` 轮询让权）、上电写指针寻址与故障残页刷盘 |
| `Task_Monitor` | `IDLE + 1` | 128 | 1 Hz 更新 `g_sys_monitor` 堆/栈水位及各模块统计 |

## 实测指标汇总

| 测试项 | 配置 / 工况 | 实测结果 | 详细记录 |
| :--- | :--- | :--- | :--- |
| 921600 bps 全双工压测 | 19,161 帧 (`1,114,966 B`)，双 DMA + 双 SPSC RB + 零空窗续发 | 0 丢包，0 错码，0 ORE，`89.13 KB/s` (理论上限 99.03%) | [压测报告](docs/03_stress_test_report.md) |
| 姿态滤波算力与抗温漂对比 | 72 MHz 无 FPU，注入 `σ=1.2°` 噪声与 `+12°/s` 零偏阶跃 | 互补滤波 `5.43 us` / 静差 `+2.97°`；二状态 Kalman `39.93 us` / 静差 `+0.03°`，RMSE `2.37° -> 0.49°` | [滤波对比脚本](scripts/bench_kalman_vs_comp.py) |
| 串口 Lock-Step HIL 闭环 | 250 级俯仰刚体模型（15 ms 电机滞后，阶跃 + 侧风阵风） | 超调 `0.00%`，阵风峰值误差 `5.72° -> 3.37°`，侧风静差 `2.83° -> 0.08°`，DWT 单拍 `42.6 / 96 us` | [HIL 仿真器](scripts/hil_sim.py) |
| W25Q64 异步黑匣子并发 | 后台 4 KB 擦除 (`36 ms`) + 256 B 页写 (`4~5 ms`) 并发 | 200 Hz 连续写入 `12,144` 条 0 丢弃；`~920 Hz` HIL 并发下控制环 DWT `43.0 / 95 us` (基线 `42.6 / 96 us`) | [黑匣子工具](scripts/blackbox_tool.py) |
| 断电续写与故障残页落盘 | 非整页步数 `k=115` 触发 `>55°` 翻车保护，随后 ST-Link 硬复位 | 重启扫描自动恢复 `write_addr=0x000F00`，完整导出 `117` 条 (`bad_crc=0`) 含翻车末帧 | [事故回放测试](scripts/test_crash_replay.py) |
| 内存与栈水位 | 全功能 5 任务 (`Debug -O0`) | 静态 RAM `20,000 / 20,480 B` (97.66%)，Flash `52,884 / 65,536 B`，各任务剩余栈 `54~148 words` | [压测报告](docs/03_stress_test_report.md) |

## 实测曲线

### 1. 921600 bps Lock-Step HIL 串级 PID 闭环与 DWT 耗时
![HIL Closed-Loop Result](docs/assets/hil_closed_loop_result.png)

### 2. 超限翻车触发 Failsafe 残页落盘与硬复位后黑匣子回放
![Post-Reset Blackbox Replay](docs/assets/fault_blackbox_replay.png)

### 3. 无 FPU Cortex-M3 二状态 1D 卡尔曼与一阶互补滤波同台对比
![Kalman vs Complementary](docs/assets/kalman_vs_complementary.png)

## 目录结构

```text
.
├── firmware/
│   ├── App/
│   │   ├── ring_buffer.{h,c}    # SPSC 无锁环形缓冲
│   │   ├── uart_engine.{h,c}    # USART2 双 DMA + IDLE + 零空窗续发 + ORE 恢复
│   │   ├── protocol.{h,c}       # CRC16-CCITT 二进制协议状态机
│   │   ├── mpu6050.{h,c}        # I2C1 400kHz 驱动与 9 脉冲总线恢复
│   │   ├── attitude.{h,c}       # 零偏校准、互补滤波与二状态 1D 卡尔曼滤波
│   │   ├── flight_ctrl.{h,c}    # 4 态安全状态机、串级 PID 与 HIL 步进
│   │   ├── w25q64.{h,c}         # 寄存器级软件 SPI Mode 0 驱动
│   │   └── blackbox.{h,c}       # 32B CRC16 环形黑匣子、上电寻址与残页刷盘
│   ├── Core/                    # CubeMX 初始化代码与 freertos.c 任务编排
│   └── CMakeLists.txt
├── pc_sandbox/                  # SPSC RingBuffer 单元测试与 volatile 反汇编实验
├── scripts/                     # 串口压测、HIL 仿真、事故回放与黑匣子导出脚本
└── docs/
    ├── 01_volatile_and_barriers.md
    ├── 02_pendsv_context_switch.md
    ├── 03_stress_test_report.md
    └── assets/
```

## 编译与测试

```powershell
# 编译与烧录
cd firmware
cmake --preset Debug
cmake --build build/Debug
STM32_Programmer_CLI -c port=SWD -w build/Debug/firmware.elf -v -rst

# 返回仓库根目录运行测试脚本
cd ..
python scripts/uart_stress_test.py --port COM3 --baud 921600 --bytes 1000000 --mode frame
python scripts/hil_sim.py --port COM3 --baud 921600
python scripts/test_crash_replay.py
python scripts/bench_kalman_vs_comp.py
python scripts/blackbox_tool.py status
```
