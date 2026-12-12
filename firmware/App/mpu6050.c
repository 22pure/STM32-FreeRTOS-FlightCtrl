/**
 * @file    mpu6050.c
 * @brief   MPU6050 6-axis IMU I2C1 driver with STM32F103 I2C BUSY recovery
 */

#include "mpu6050.h"
#include "i2c.h"
#include "FreeRTOS.h"
#include "task.h"

/* MPU6050 register map */
#define MPU_REG_SMPLRT_DIV      0x19U
#define MPU_REG_CONFIG          0x1AU
#define MPU_REG_GYRO_CONFIG     0x1BU
#define MPU_REG_ACCEL_CONFIG    0x1CU
#define MPU_REG_ACCEL_XOUT_H    0x3BU
#define MPU_REG_PWR_MGMT_1      0x6BU
#define MPU_REG_WHO_AM_I        0x75U

#define MPU_I2C_TIMEOUT_MS      10U

static mpu6050_status_t s_status = {0};

static void i2c_delay_short(void)
{
    for (volatile uint32_t i = 0; i < 120U; ++i) {
        __NOP();
    }
}

void mpu6050_i2c_bus_recover(void)
{
    GPIO_InitTypeDef gpio = {0};

    /* Disable I2C1 peripheral before taking manual control of PB6/PB7 */
    HAL_I2C_DeInit(&hi2c1);

    __HAL_RCC_GPIOB_CLK_ENABLE();
    gpio.Pin   = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode  = GPIO_MODE_OUTPUT_OD;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* Release both lines high */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
    i2c_delay_short();

    /* Clock up to 9 SCL pulses so any slave stuck mid-byte releases SDA */
    for (int i = 0; i < 9; ++i) {
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_SET) {
            break;
        }
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        i2c_delay_short();
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        i2c_delay_short();
    }

    /* Generate a clean STOP condition: SDA low -> SCL high -> SDA high */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
    i2c_delay_short();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
    i2c_delay_short();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    i2c_delay_short();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
    i2c_delay_short();

    /* Hardware reset I2C1 peripheral clock to clear STM32F103 stuck BUSY flag */
    __HAL_RCC_I2C1_FORCE_RESET();
    i2c_delay_short();
    __HAL_RCC_I2C1_RELEASE_RESET();

    MX_I2C1_Init();
    s_status.recover_cnt++;
}

static bool mpu_write_reg(uint8_t reg, uint8_t val)
{
    return (HAL_I2C_Mem_Write(&hi2c1, MPU6050_I2C_ADDR_HAL, reg,
                              I2C_MEMADD_SIZE_8BIT, &val, 1U,
                              MPU_I2C_TIMEOUT_MS) == HAL_OK);
}

static bool mpu_read_regs(uint8_t reg, uint8_t *buf, uint16_t len)
{
    return (HAL_I2C_Mem_Read(&hi2c1, MPU6050_I2C_ADDR_HAL, reg,
                             I2C_MEMADD_SIZE_8BIT, buf, len,
                             MPU_I2C_TIMEOUT_MS) == HAL_OK);
}

bool mpu6050_init(uint8_t *out_who_am_i)
{
    uint8_t who = 0U;

    s_status.init_ok = 0U;
    s_status.who_am_i = 0U;

    /* If STM32F103 I2C1 BUSY flag is stuck after reset, recover bus first */
    if (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) != RESET) {
        mpu6050_i2c_bus_recover();
    }

    if (!mpu_read_regs(MPU_REG_WHO_AM_I, &who, 1U)) {
        mpu6050_i2c_bus_recover();
        if (!mpu_read_regs(MPU_REG_WHO_AM_I, &who, 1U)) {
            if (out_who_am_i != NULL) {
                *out_who_am_i = 0U;
            }
            return false;
        }
    }

    s_status.who_am_i = who;
    if (out_who_am_i != NULL) {
        *out_who_am_i = who;
    }

    /* Official MPU6050 = 0x68; some compatible modules report 0x98 or 0x70 */
    if (who != 0x68U && who != 0x98U && who != 0x70U) {
        return false;
    }

    /* 1. Reset device */
    if (!mpu_write_reg(MPU_REG_PWR_MGMT_1, 0x80U)) {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(50));

    /* 2. Wake up, clock source = PLL with X-axis gyro reference */
    if (!mpu_write_reg(MPU_REG_PWR_MGMT_1, 0x01U)) {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    /* 3. DLPF = 3 (~44Hz Accel / 42Hz Gyro bandwidth, 1kHz internal gyro rate) */
    if (!mpu_write_reg(MPU_REG_CONFIG, 0x03U)) {
        return false;
    }

    /* 4. Sample Rate = 1000Hz / (1 + 4) = 200Hz */
    if (!mpu_write_reg(MPU_REG_SMPLRT_DIV, 0x04U)) {
        return false;
    }

    /* 5. Gyro full scale = ±500 deg/s (FS_SEL = 1 -> 0x08) */
    if (!mpu_write_reg(MPU_REG_GYRO_CONFIG, 0x08U)) {
        return false;
    }

    /* 6. Accel full scale = ±2g (AFS_SEL = 0 -> 0x00) */
    if (!mpu_write_reg(MPU_REG_ACCEL_CONFIG, 0x00U)) {
        return false;
    }

    s_status.init_ok = 1U;
    return true;
}

bool mpu6050_read_raw(mpu6050_raw_t *out_raw)
{
    uint8_t buf[14];

    if (out_raw == NULL) {
        return false;
    }

    if (!mpu_read_regs(MPU_REG_ACCEL_XOUT_H, buf, sizeof(buf))) {
        s_status.read_err_cnt++;
        if (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) != RESET) {
            mpu6050_i2c_bus_recover();
        }
        return false;
    }

    out_raw->ax   = (int16_t)((uint16_t)buf[0]  << 8 | buf[1]);
    out_raw->ay   = (int16_t)((uint16_t)buf[2]  << 8 | buf[3]);
    out_raw->az   = (int16_t)((uint16_t)buf[4]  << 8 | buf[5]);
    out_raw->temp = (int16_t)((uint16_t)buf[6]  << 8 | buf[7]);
    out_raw->gx   = (int16_t)((uint16_t)buf[8]  << 8 | buf[9]);
    out_raw->gy   = (int16_t)((uint16_t)buf[10] << 8 | buf[11]);
    out_raw->gz   = (int16_t)((uint16_t)buf[12] << 8 | buf[13]);

    s_status.last_raw = *out_raw;
    s_status.read_ok_cnt++;
    return true;
}

void mpu6050_get_status(mpu6050_status_t *out_status)
{
    if (out_status != NULL) {
        *out_status = s_status;
    }
}
