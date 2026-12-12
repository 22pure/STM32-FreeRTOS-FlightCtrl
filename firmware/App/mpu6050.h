/**
 * @file    mpu6050.h
 * @brief   MPU6050 6-axis IMU I2C1 driver (400kHz Fast Mode, burst 14-byte read + I2C bus recovery)
 */

#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 7-bit I2C address 0x68 (AD0 = GND) -> HAL 8-bit shifted address 0xD0 */
#define MPU6050_I2C_ADDR_7BIT   0x68U
#define MPU6050_I2C_ADDR_HAL    (MPU6050_I2C_ADDR_7BIT << 1)

/* Scale factors matching mpu6050_init(): Accel ±2g, Gyro ±500 deg/s */
#define MPU6050_ACCEL_LSB_PER_G     16384.0f
#define MPU6050_GYRO_LSB_PER_DPS    65.5f

typedef struct {
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t temp;
    int16_t gx;
    int16_t gy;
    int16_t gz;
} mpu6050_raw_t;

typedef struct {
    uint8_t  who_am_i;      /* Expected 0x68 (some clones report 0x98/0x70) */
    uint8_t  init_ok;       /* 1 = initialized and responding */
    uint32_t read_ok_cnt;   /* Successful 14-byte burst reads */
    uint32_t read_err_cnt;  /* Failed I2C reads */
    uint32_t recover_cnt;   /* I2C bus lockup recovery count */
    mpu6050_raw_t last_raw; /* Latest raw sample */
} mpu6050_status_t;

/**
 * @brief  Recover I2C1 bus if SDA is held low by a slave after MCU reset (9 SCL pulses + STOP)
 */
void mpu6050_i2c_bus_recover(void);

/**
 * @brief  Initialize MPU6050: verify WHO_AM_I, wake up (PLL X-gyro), 200Hz sample rate,
 *         DLPF ~42Hz, Gyro ±500 dps, Accel ±2g.
 * @param  out_who_am_i  Optional pointer to receive the raw WHO_AM_I register value.
 * @return true if chip responded and configuration succeeded.
 */
bool mpu6050_init(uint8_t *out_who_am_i);

/**
 * @brief  Burst-read 14 bytes (Accel XYZ, Temp, Gyro XYZ) in a single I2C transaction.
 * @return true on HAL_OK.
 */
bool mpu6050_read_raw(mpu6050_raw_t *out_raw);

/**
 * @brief  Get diagnostic counters and latest sample.
 */
void mpu6050_get_status(mpu6050_status_t *out_status);

#ifdef __cplusplus
}
#endif

#endif /* MPU6050_H */
