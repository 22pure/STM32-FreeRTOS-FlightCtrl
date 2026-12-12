/**
 * @file    w25q64.h
 * @brief   W25Q64 8MB SPI Flash driver (register-level software SPI Mode 0 on Keysking #17 USER_GPIO)
 *
 * Pinout (Keysking STM32_KIT #17 USER_GPIO, 3.3V ONLY):
 *   CS   -> PB1   (Output PP, idle HIGH)
 *   SCK  -> PB3   (Output PP, idle LOW, JTAG disabled via SWJ_NOJTAG)
 *   MOSI -> PA15  (Output PP, JTAG disabled via SWJ_NOJTAG)
 *   MISO -> PA12  (Input Pull-Up)
 */

#ifndef W25Q64_H
#define W25Q64_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define W25Q64_PAGE_SIZE        256U
#define W25Q64_SECTOR_SIZE      4096U
#define W25Q64_TOTAL_SIZE       (8U * 1024U * 1024U) /* 8 MB */

#define W25Q64_JEDEC_ID_WINBOND 0xEF4017UL

/**
 * @brief  Initialize software SPI GPIOs (disabling JTAG on PA15/PB3) and probe JEDEC ID.
 * @param  out_jedec_id  Optional pointer to receive 24-bit JEDEC ID (e.g. 0xEF4017).
 * @return true if a valid Winbond/compatible SPI Flash responded; false if unconnected.
 */
bool w25q64_init(uint32_t *out_jedec_id);

/**
 * @brief  Read 24-bit JEDEC ID (Manufacturer + Memory Type + Capacity).
 */
uint32_t w25q64_read_jedec_id(void);

/**
 * @brief  Wait until Flash WIP (Write-In-Progress) clears, yielding to FreeRTOS via vTaskDelay(1).
 */
bool w25q64_wait_busy(uint32_t timeout_ms);

/**
 * @brief  Erase a 4KB sector containing addr (~45ms, yields CPU while polling WIP).
 */
bool w25q64_erase_sector_4k(uint32_t addr);

/**
 * @brief  Program up to 256 bytes within a single page boundary (~0.7..3ms, yields CPU).
 */
bool w25q64_write_page(uint32_t addr, const uint8_t *data, uint16_t len);

/**
 * @brief  Read arbitrary length of bytes starting at 24-bit addr.
 */
bool w25q64_read(uint32_t addr, uint8_t *buf, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* W25Q64_H */
