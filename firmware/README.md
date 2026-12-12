# Firmware (STM32F103C8T6 + FreeRTOS)

STM32CubeMX-generated CMake project (`firmware.ioc`) with application modules isolated under `App/`.

## Toolchain
- `arm-none-eabi-gcc` (14.3.1), `CMake` + `Ninja`, `STM32_Programmer_CLI` (SWD)

## Build & Flash
```powershell
cmake --preset Debug
cmake --build build/Debug
STM32_Programmer_CLI -c port=SWD -w build/Debug/firmware.elf -v -rst
```

## Key Configuration
- System Clock: 72 MHz (8 MHz HSE, PLL x9), HAL Timebase: `TIM3`, Debug: `SWD`
- `USART2` (`PA2`/`PA3`): 921600 bps 8N1, `DMA1_Channel6` (RX Circular), `DMA1_Channel7` (TX Normal)
- `I2C1` (`PB6`/`PB7`): 400 kHz Fast Mode (`MPU6050` @ `0x68`)
- `W25Q64` Software SPI: `CS=PB1`, `SCK=PB3`, `MOSI=PA15`, `MISO=PA12` (`SWJ_NOJTAG` enabled)
- Status RGB LED: `PA6` (B), `PA7` (G), `PB0` (R)
- FreeRTOS: `CMSIS_V2`, `heap_4` (`configTOTAL_HEAP_SIZE = 5632`), `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5`
