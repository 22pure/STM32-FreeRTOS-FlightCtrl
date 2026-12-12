/**
 * @file    attitude.c
 * @brief   200Hz IMU gyro zero-bias calibration + 1st-order Complementary vs 2-State 1D Kalman Filter
 */

#include "attitude.h"
#include "stm32f1xx.h"
#include <math.h>
#include <string.h>

#define ATT_CAL_SAMPLES     200U          /* 200 samples @ 200Hz = 1.0 s stationary calibration */
#define RAD_TO_DEG_F        57.2957795f

/* Dedicated state for PROTO_CMD_FILTER_BENCH (0x08) */
static float       s_bench_comp_angle = 0.0f;
static kalman_1d_t s_bench_kf;
static uint8_t     s_bench_init_done  = 0U;

void kalman_1d_init(kalman_1d_t *kf, float init_angle_deg)
{
    if (kf == NULL) {
        return;
    }
    kf->angle     = init_angle_deg;
    kf->bias      = 0.0f;
    kf->p00       = 1.0f;
    kf->p01       = 0.0f;
    kf->p10       = 0.0f;
    kf->p11       = 1.0f;
    kf->q_angle   = 0.002f;
    kf->q_bias    = 0.030f;
    kf->r_measure = 0.080f;
}

float kalman_1d_update(kalman_1d_t *kf, float meas_angle_deg, float gyro_dps, float dt)
{
    /* 1. Time Update (Predict): x_k|k-1 = F * x_k-1 + B * u */
    float rate = gyro_dps - kf->bias;
    kf->angle += dt * rate;

    /* P_k|k-1 = F * P_k-1 * F^T + Q (unrolled 2x2 scalar algebra for no-FPU Cortex-M3) */
    kf->p00 += dt * (dt * kf->p11 - kf->p01 - kf->p10 + kf->q_angle);
    kf->p01 -= dt * kf->p11;
    kf->p10 -= dt * kf->p11;
    kf->p11 += kf->q_bias * dt;

    /* 2. Measurement Update (Correct) */
    float y  = meas_angle_deg - kf->angle;       /* Innovation */
    float s  = kf->p00 + kf->r_measure;          /* Innovation variance */
    float k0 = kf->p00 / s;                      /* Kalman gain for angle */
    float k1 = kf->p10 / s;                      /* Kalman gain for dynamic gyro bias */

    kf->angle += k0 * y;
    kf->bias  += k1 * y;

    float p00_t = kf->p00;
    float p01_t = kf->p01;
    kf->p00 -= k0 * p00_t;
    kf->p01 -= k0 * p01_t;
    kf->p10 -= k1 * p00_t;
    kf->p11 -= k1 * p01_t;

    return kf->angle;
}

static void compute_accel_angles(const mpu6050_raw_t *raw, float *roll_deg, float *pitch_deg)
{
    float ax = (float)raw->ax;
    float ay = (float)raw->ay;
    float az = (float)raw->az;

    *roll_deg  = atan2f(ay, az) * RAD_TO_DEG_F;
    *pitch_deg = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG_F;
}

void attitude_init(attitude_state_t *st, float alpha)
{
    if (st == NULL) {
        return;
    }
    memset(st, 0, sizeof(*st));
    st->alpha = (alpha > 0.0f && alpha < 1.0f) ? alpha : 0.98f;
    kalman_1d_init(&st->kf_roll, 0.0f);
    kalman_1d_init(&st->kf_pitch, 0.0f);
}

bool attitude_update(attitude_state_t *st, const mpu6050_raw_t *raw, float dt)
{
    if (st == NULL || raw == NULL) {
        return false;
    }

    /* Phase 1: Startup stationary gyro zero-rate bias calibration (1.0 s) */
    if (!st->calibrated) {
        st->cal_sum_gx += (int32_t)raw->gx;
        st->cal_sum_gy += (int32_t)raw->gy;
        st->cal_sum_gz += (int32_t)raw->gz;
        st->cal_count++;

        if (st->cal_count >= ATT_CAL_SAMPLES) {
            st->gx_bias = (float)st->cal_sum_gx / (float)ATT_CAL_SAMPLES;
            st->gy_bias = (float)st->cal_sum_gy / (float)ATT_CAL_SAMPLES;
            st->gz_bias = (float)st->cal_sum_gz / (float)ATT_CAL_SAMPLES;

            compute_accel_angles(raw, &st->roll_acc, &st->pitch_acc);
            st->roll_gyro  = st->roll_acc;
            st->pitch_gyro = st->pitch_acc;
            st->roll_filt  = st->roll_acc;
            st->pitch_filt = st->pitch_acc;
            kalman_1d_init(&st->kf_roll, st->roll_acc);
            kalman_1d_init(&st->kf_pitch, st->pitch_acc);
            st->roll_kf    = st->roll_acc;
            st->pitch_kf   = st->pitch_acc;
            st->calibrated = 1U;
            return true;
        }
        return false;
    }

    /* Phase 2: 200Hz sensor fusion (side-by-side Complementary + 2-State Kalman) */
    compute_accel_angles(raw, &st->roll_acc, &st->pitch_acc);

    st->gx_dps = ((float)raw->gx - st->gx_bias) / MPU6050_GYRO_LSB_PER_DPS;
    st->gy_dps = ((float)raw->gy - st->gy_bias) / MPU6050_GYRO_LSB_PER_DPS;
    st->gz_dps = ((float)raw->gz - st->gz_bias) / MPU6050_GYRO_LSB_PER_DPS;

    st->roll_gyro  += st->gx_dps * dt;
    st->pitch_gyro += st->gy_dps * dt;

    float a = st->alpha;
    uint32_t c0 = DWT->CYCCNT;
    st->roll_filt  = a * (st->roll_filt  + st->gx_dps * dt) + (1.0f - a) * st->roll_acc;
    uint32_t c1 = DWT->CYCCNT;
    st->pitch_filt = a * (st->pitch_filt + st->gy_dps * dt) + (1.0f - a) * st->pitch_acc;

    uint32_t k0 = DWT->CYCCNT;
    st->roll_kf  = kalman_1d_update(&st->kf_roll, st->roll_acc, st->gx_dps, dt);
    uint32_t k1 = DWT->CYCCNT;
    st->pitch_kf = kalman_1d_update(&st->kf_pitch, st->pitch_acc, st->gy_dps, dt);

    st->comp_cycles = c1 - c0;
    st->kf_cycles   = k1 - k0;
    return true;
}

void attitude_filter_bench_step(const filter_bench_req_t *req, filter_bench_rsp_t *rsp)
{
    if (req == NULL || rsp == NULL) {
        return;
    }

    if (!s_bench_init_done || (req->flags & 0x01U) != 0U) {
        s_bench_comp_angle = req->acc_angle_deg;
        kalman_1d_init(&s_bench_kf, req->acc_angle_deg);
        s_bench_init_done = 1U;
    }

    float dt = req->dt_s;
    if (!isfinite(dt) || dt < 0.0005f || dt > 0.05f) {
        dt = 0.005f;
    }

    /* 1. Time 1st-order Complementary Filter (alpha = 0.98) */
    uint32_t c0 = DWT->CYCCNT;
    s_bench_comp_angle = 0.98f * (s_bench_comp_angle + req->gyro_dps * dt) + 0.02f * req->acc_angle_deg;
    uint32_t c1 = DWT->CYCCNT;

    /* 2. Time 2-State 1D Kalman Filter (angle + dynamic gyro bias) */
    uint32_t k0 = DWT->CYCCNT;
    float kf_ang = kalman_1d_update(&s_bench_kf, req->acc_angle_deg, req->gyro_dps, dt);
    uint32_t k1 = DWT->CYCCNT;

    rsp->comp_angle  = s_bench_comp_angle;
    rsp->kf_angle    = kf_ang;
    rsp->kf_bias_dps = s_bench_kf.bias;
    rsp->comp_cycles = c1 - c0;
    rsp->kf_cycles   = k1 - k0;
    rsp->reserved    = 0U;
}
