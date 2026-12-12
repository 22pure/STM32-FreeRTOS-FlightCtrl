/**
 * @file    attitude.h
 * @brief   200Hz IMU gyro zero-bias calibration + 1st-order Complementary vs 2-State 1D Kalman Filter
 */

#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <stdint.h>
#include <stdbool.h>
#include "mpu6050.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Unrolled 2-state 1D Kalman filter: x = [angle_deg, gyro_bias_dps]^T */
typedef struct {
    float angle;     /* Estimated tilt angle (deg) */
    float bias;      /* Online estimated dynamic gyro bias (deg/s) */
    float p00;       /* Error covariance matrix P (2x2) */
    float p01;
    float p10;
    float p11;
    float q_angle;   /* Process noise variance for angle */
    float q_bias;    /* Process noise variance for gyro bias drift */
    float r_measure; /* Measurement noise variance for accelerometer angle */
} kalman_1d_t;

typedef struct __attribute__((packed)) {
    float    acc_angle_deg;
    float    gyro_dps;
    float    dt_s;
    uint32_t flags; /* bit0: reset both filters to acc_angle_deg */
} filter_bench_req_t;

typedef struct __attribute__((packed)) {
    float    comp_angle;
    float    kf_angle;
    float    kf_bias_dps;
    uint32_t comp_cycles; /* Exact Cortex-M3 DWT->CYCCNT cycles @ 72MHz */
    uint32_t kf_cycles;   /* Exact Cortex-M3 DWT->CYCCNT cycles @ 72MHz */
    uint32_t reserved;
} filter_bench_rsp_t;

typedef struct {
    /* Calibrated gyro bias in raw LSB */
    float gx_bias;
    float gy_bias;
    float gz_bias;

    /* Pure accelerometer tilt angles (deg) */
    float roll_acc;
    float pitch_acc;

    /* Pure gyro integrated angles (deg) */
    float roll_gyro;
    float pitch_gyro;

    /* 1st-order Complementary filtered angles (deg) */
    float roll_filt;
    float pitch_filt;

    /* 2-State 1D Kalman filtered angles (deg) */
    float roll_kf;
    float pitch_kf;
    kalman_1d_t kf_roll;
    kalman_1d_t kf_pitch;

    /* Calibrated angular rates (deg/s) */
    float gx_dps;
    float gy_dps;
    float gz_dps;

    /* Latest single-axis DWT cycle counts on live IMU */
    uint32_t comp_cycles;
    uint32_t kf_cycles;

    /* Filter state */
    float    alpha;
    uint8_t  calibrated;
    uint16_t cal_count;
    int32_t  cal_sum_gx;
    int32_t  cal_sum_gy;
    int32_t  cal_sum_gz;
} attitude_state_t;

void  kalman_1d_init(kalman_1d_t *kf, float init_angle_deg);
float kalman_1d_update(kalman_1d_t *kf, float meas_angle_deg, float gyro_dps, float dt);

void  attitude_init(attitude_state_t *st, float alpha);
bool  attitude_update(attitude_state_t *st, const mpu6050_raw_t *raw, float dt);

/**
 * @brief  Run one controlled side-by-side benchmark step (Complementary vs 2-State Kalman)
 *         timed with Cortex-M3 DWT->CYCCNT for PROTO_CMD_FILTER_BENCH (0x08).
 */
void  attitude_filter_bench_step(const filter_bench_req_t *req, filter_bench_rsp_t *rsp);

#ifdef __cplusplus
}
#endif

#endif /* ATTITUDE_H */
