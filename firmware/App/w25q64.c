/**
 * @file    w25q64.c
 * @brief   W25Q64 register-level software SPI Mode 0 driver (preemptible & FreeRTOS-friendly)
 */

#include "w25q64.h"
#include "stm32f1xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"

/* Pin definitions matching Keysking STM32_KIT #17 USER_GPIO */
#define W25_CS_PORT     GPIOB
#define W25_CS_PIN      GPIO_PIN_1
#define W25_SCK_PORT    GPIOB
#define W25_SCK_PIN     GPIO_PIN_3
#define W25_MOSI_PORT   GPIOA
#define W25_MOSI_PIN    GPIO_PIN_15
#define W25_MISO_PORT   GPIOA
#define W25_MISO_PIN    GPIO_PIN_12

/* Fast BSRR/IDR inline helpers */
#define W25_CS_LOW()    (W25_CS_PORT->BRR   = W25_CS_PIN)
#define W25_CS_HIGH()   (W25_CS_PORT->BSRR  = W25_CS_PIN)
#define W25_SCK_LOW()   (W25_SCK_PORT->BRR  = W25_SCK_PIN)
#define W25_SCK_HIGH()  (W25_SCK_PORT->BSRR = W25_SCK_PIN)
#define W25_MOSI_LOW()  (W25_MOSI_PORT->BRR  = W25_MOSI_PIN)
#define W25_MOSI_HIGH() (W25_MOSI_PORT->BSRR = W25_MOSI_PIN)
#define W25_MISO_READ() ((W25_MISO_PORT->IDR & W25_MISO_PIN) != 0U)

/* W25Q64 command opcodes */
#define W25_CMD_WRITE_ENABLE    0x06U
#define W25_CMD_READ_SR1        0x05U
#define W25_CMD_READ_DATA       0x03U
#define W25_CMD_PAGE_PROGRAM    0x02U
#define W25_CMD_SECTOR_ERASE    0x20U
#define W25_CMD_JEDEC_ID        0x9FU
#define W25_CMD_RELEASE_PD      0xABU

static uint8_t spi_xfer_byte(uint8_t tx)
{
    uint8_t rx = 0U;

    /* SPI Mode 0 (CPOL=0, CPHA=0): shift MSB first, sample MISO on rising SCK edge.
     * Fully preemptible by higher-priority FreeRTOS tasks at any bit boundary. */
    for (uint8_t i = 0U; i < 8U; ++i) {
        if ((tx & 0x80U) != 0U) {
            W25_MOSI_HIGH();
        } else {
            W25_MOSI_LOW();
        }
        tx <<= 1U;

        W25_SCK_HIGH();
        rx <<= 1U;
        if (W25_MISO_READ()) {
            rx |= 0x01U;
        }
        W25_SCK_LOW();
    }
    return rx;
}

static void w25_write_enable(void)
{
    W25_CS_LOW();
    (void)spi_xfer_byte(W25_CMD_WRITE_ENABLE);
    W25_CS_HIGH();
}

static uint8_t w25_read_sr1(void)
{
    W25_CS_LOW();
    (void)spi_xfer_byte(W25_CMD_READ_SR1);
    uint8_t sr1 = spi_xfer_byte(0xFFU);
    W25_CS_HIGH();
    return sr1;
}

uint32_t w25q64_read_jedec_id(void)
{
    W25_CS_LOW();
    (void)spi_xfer_byte(W25_CMD_JEDEC_ID);
    uint32_t mfg  = spi_xfer_byte(0xFFU);
    uint32_t type = spi_xfer_byte(0xFFU);
    uint32_t cap  = spi_xfer_byte(0xFFU);
    W25_CS_HIGH();
    return (mfg << 16U) | (type << 8U) | cap;
}

bool w25q64_init(uint32_t *out_jedec_id)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* Release PA15 & PB3 from JTAG while keeping SWD (PA13/PA14) active */
    __HAL_AFIO_REMAP_SWJ_NOJTAG();

    /* Safe idle levels before enabling outputs */
    W25_CS_HIGH();
    W25_SCK_LOW();
    W25_MOSI_LOW();

    /* PB1 (CS), PB3 (SCK) -> 50MHz Push-Pull Output */
    gpio.Pin   = W25_CS_PIN | W25_SCK_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* PA15 (MOSI) -> 50MHz Push-Pull Output */
    gpio.Pin   = W25_MOSI_PIN;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* PA12 (MISO) -> Input with Pull-Up (reads 0xFF cleanly when unconnected) */
    gpio.Pin   = W25_MISO_PIN;
    gpio.Mode  = GPIO_MODE_INPUT;
    gpio.Pull  = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* Wake Flash from power-down if needed */
    W25_CS_LOW();
    (void)spi_xfer_byte(W25_CMD_RELEASE_PD);
    W25_CS_HIGH();
    vTaskDelay(pdMS_TO_TICKS(1));

    uint32_t id = w25q64_read_jedec_id();
    if (out_jedec_id != NULL) {
        *out_jedec_id = id;
    }

    /* Validate JEDEC ID (reject floating 0x000000 / 0xFFFFFF) */
    uint8_t mfg = (uint8_t)((id >> 16U) & 0xFFU);
    uint8_t cap = (uint8_t)(id & 0xFFU);
    if (id == 0x000000UL || id == 0xFFFFFFUL) {
        return false;
    }
    /* Accept Winbond (0xEF), GigaDevice (0xC8), Boya/Puya/MXIC (0x68/0x85/0xC2) with >= 1MB */
    return (mfg == 0xEFU || mfg == 0xC8U || mfg == 0x68U || mfg == 0x85U || mfg == 0xC2U) &&
           (cap >= 0x14U && cap <= 0x19U);
}

bool w25q64_wait_busy(uint32_t timeout_ms)
{
    TickType_t start = xTaskGetTickCount();
    TickType_t limit = pdMS_TO_TICKS(timeout_ms);

    while ((w25_read_sr1() & 0x01U) != 0U) {
        if ((xTaskGetTickCount() - start) >= limit) {
            return false;
        }
        /* Yield CPU so 200Hz attitude / HIL tasks suffer ZERO starvation during 45ms erase */
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    return true;
}

bool w25q64_erase_sector_4k(uint32_t addr)
{
    addr &= ~(W25Q64_SECTOR_SIZE - 1U);
    if (!w25q64_wait_busy(500U)) {
        return false;
    }

    w25_write_enable();

    W25_CS_LOW();
    (void)spi_xfer_byte(W25_CMD_SECTOR_ERASE);
    (void)spi_xfer_byte((uint8_t)((addr >> 16U) & 0xFFU));
    (void)spi_xfer_byte((uint8_t)((addr >> 8U)  & 0xFFU));
    (void)spi_xfer_byte((uint8_t)(addr & 0xFFU));
    W25_CS_HIGH();

    return w25q64_wait_busy(500U);
}

bool w25q64_write_page(uint32_t addr, const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0U || len > W25Q64_PAGE_SIZE) {
        return false;
    }
    if (!w25q64_wait_busy(50U)) {
        return false;
    }

    w25_write_enable();

    W25_CS_LOW();
    (void)spi_xfer_byte(W25_CMD_PAGE_PROGRAM);
    (void)spi_xfer_byte((uint8_t)((addr >> 16U) & 0xFFU));
    (void)spi_xfer_byte((uint8_t)((addr >> 8U)  & 0xFFU));
    (void)spi_xfer_byte((uint8_t)(addr & 0xFFU));
    for (uint16_t i = 0U; i < len; ++i) {
        (void)spi_xfer_byte(data[i]);
    }
    W25_CS_HIGH();

    return w25q64_wait_busy(50U);
}

bool w25q64_read(uint32_t addr, uint8_t *buf, uint32_t len)
{
    if (buf == NULL || len == 0U) {
        return false;
    }
    if (!w25q64_wait_busy(50U)) {
        return false;
    }

    W25_CS_LOW();
    (void)spi_xfer_byte(W25_CMD_READ_DATA);
    (void)spi_xfer_byte((uint8_t)((addr >> 16U) & 0xFFU));
    (void)spi_xfer_byte((uint8_t)((addr >> 8U)  & 0xFFU));
    (void)spi_xfer_byte((uint8_t)(addr & 0xFFU));
    for (uint32_t i = 0U; i < len; ++i) {
        buf[i] = spi_xfer_byte(0xFFU);
    }
    W25_CS_HIGH();
    return true;
}
