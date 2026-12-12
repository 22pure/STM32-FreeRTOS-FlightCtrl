/**
 * @file    flight_ctrl.c
 * @brief   4-state safety lifecycle + Cascaded Angle/Rate PID controller + HIL Failsafe latch
 */

#include "flight_ctrl.h"
#include "blackbox.h"
#include "stm32f1xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

#define CTRL_U_LIMIT            1.0f    /* Normalized actuator command limit [-1.0, +1.0] */
#define CTRL_I_LIMIT            0.45f   /* Integral anti-windup clamp */
#define CTRL_D_LPF_ALPHA        0.30f   /* 1st-order LPF on derivative of measurement */
#define CTRL_HIL_TIMEOUT_MS     500U    /* Failsafe timeout if HIL link drops while ARMED */
#define CTRL_IMU_ERR_THRESHOLD  5U      /* Consecutive 200Hz I2C read errors before FAULT_IMU_OFFLINE */

static ctrl_pid_params_t s_pid = {
    .kp_angle     = 6.5f,
    .kp_rate      = 0.0140f,
    .ki_rate      = 0.0400f,
    .kd_rate      = 0.00045f,
    .max_rate_dps = 250.0f
};

static volatile ctrl_mode_t s_mode          = CTRL_MODE_REAL_IMU;
static volatile fc_state_t  s_state         = FC_STATE_CALIBRATING;
static volatile fc_fault_t  s_fault         = FC_FAULT_NONE;
static volatile uint8_t     s_imu_cal_done  = 0U;
static volatile TickType_t  s_last_hil_tick = 0U;

/* Internal PID states */
static float   s_i_term        = 0.0f;
static float   s_prev_rate     = 0.0f;
static float   s_d_filt        = 0.0f;
static uint8_t s_has_prev_rate = 0U;

/* Last observed kinematics (captured into Crash Tail Flush when FAILSAFE trips) */
static float   s_last_target_deg = 0.0f;
static float   s_last_angle_deg  = 0.0f;
static float   s_last_rate_dps   = 0.0f;

static volatile ctrl_status_t s_status = {0};

static inline float clampf(float v, float lo, float hi)
{
    if (v > hi) {
        return hi;
    }
    if (v < lo) {
        return lo;
    }
    return v;
}

static void sync_status_locked(void)
{
    s_status.mode            = (uint8_t)s_mode;
    s_status.state           = (uint8_t)s_state;
    s_status.fault_code      = (uint8_t)s_fault;
    s_status.failsafe_active = (s_state == FC_STATE_FAILSAFE) ? 1U : 0U;
}

void flight_ctrl_init(void)
{
    s_mode          = CTRL_MODE_REAL_IMU;
    s_state         = FC_STATE_CALIBRATING;
    s_fault         = FC_FAULT_NONE;
    s_imu_cal_done  = 0U;
    s_last_hil_tick = 0U;
    memset((void *)&s_status, 0, sizeof(s_status));
    flight_ctrl_reset_state();
    taskENTER_CRITICAL();
    sync_status_locked();
    taskEXIT_CRITICAL();
}

void flight_ctrl_reset_state(void)
{
    taskENTER_CRITICAL();
    s_i_term            = 0.0f;
    s_prev_rate         = 0.0f;
    s_d_filt            = 0.0f;
    s_has_prev_rate     = 0U;
    s_status.last_u_cmd = 0.0f;
    taskEXIT_CRITICAL();
}

void flight_ctrl_notify_calibrated(void)
{
    taskENTER_CRITICAL();
    s_imu_cal_done = 1U;
    if (s_state == FC_STATE_CALIBRATING) {
        s_state = FC_STATE_DISARMED;
        sync_status_locked();
    }
    taskEXIT_CRITICAL();
}

fc_state_t flight_ctrl_get_state(void)
{
    return s_state;
}

fc_fault_t flight_ctrl_get_fault(void)
{
    return s_fault;
}

void flight_ctrl_trip_fault(fc_fault_t fault)
{
    bool newly_tripped = false;

    taskENTER_CRITICAL();
    if (s_state != FC_STATE_FAILSAFE) {
        s_state = FC_STATE_FAILSAFE;
        s_fault = fault;
        s_status.failsafe_trips++;
        s_i_term            = 0.0f;
        s_prev_rate         = 0.0f;
        s_d_filt            = 0.0f;
        s_has_prev_rate     = 0U;
        s_status.last_u_cmd = 0.0f;
        sync_status_locked();
        newly_tripped = true;
    }
    taskEXIT_CRITICAL();

    if (newly_tripped) {
        blackbox_trigger_crash_flush((uint8_t)fault, s_last_target_deg,
                                     s_last_angle_deg, s_last_rate_dps);
    }
}

bool flight_ctrl_arm(void)
{
    bool ok = false;

    taskENTER_CRITICAL();
    /* Safety interlock: cannot arm while CALIBRATING or latched in FAILSAFE */
    if (s_state == FC_STATE_DISARMED || s_state == FC_STATE_ARMED) {
        /* In REAL_IMU mode, require gyro bias calibration to have completed */
        if (s_mode == CTRL_MODE_REAL_IMU && !s_imu_cal_done) {
            ok = false;
        } else {
            s_state         = FC_STATE_ARMED;
            s_fault         = FC_FAULT_NONE;
            s_last_hil_tick = xTaskGetTickCount();
            s_i_term        = 0.0f;
            s_prev_rate     = 0.0f;
            s_d_filt        = 0.0f;
            s_has_prev_rate = 0U;
            s_status.last_u_cmd = 0.0f;
            sync_status_locked();
            ok = true;
        }
    }
    taskEXIT_CRITICAL();
    return ok;
}

bool flight_ctrl_disarm(void)
{
    bool ok = false;

    taskENTER_CRITICAL();
    /* Latched FAILSAFE requires explicit CLEAR_FAULT before disarm/re-arm */
    if (s_state == FC_STATE_ARMED || s_state == FC_STATE_DISARMED) {
        s_state             = FC_STATE_DISARMED;
        s_i_term            = 0.0f;
        s_prev_rate         = 0.0f;
        s_d_filt            = 0.0f;
        s_has_prev_rate     = 0U;
        s_status.last_u_cmd = 0.0f;
        sync_status_locked();
        ok = true;
    }
    taskEXIT_CRITICAL();
    return ok;
}

bool flight_ctrl_clear_fault(void)
{
    bool ok = false;

    taskENTER_CRITICAL();
    if (s_state == FC_STATE_FAILSAFE) {
        /* Return to safe DISARMED standby (or CALIBRATING if physical IMU not calibrated yet) */
        s_fault             = FC_FAULT_NONE;
        s_state             = (s_mode == CTRL_MODE_REAL_IMU && !s_imu_cal_done)
                                  ? FC_STATE_CALIBRATING
                                  : FC_STATE_DISARMED;
        s_i_term            = 0.0f;
        s_prev_rate         = 0.0f;
        s_d_filt            = 0.0f;
        s_has_prev_rate     = 0U;
        s_status.last_u_cmd = 0.0f;
        sync_status_locked();
        ok = true;
    } else if (s_state == FC_STATE_DISARMED) {
        ok = true;
    }
    taskEXIT_CRITICAL();
    return ok;
}

void flight_ctrl_set_mode(ctrl_mode_t mode)
{
    taskENTER_CRITICAL();
    s_mode = mode;
    if (mode == CTRL_MODE_HIL_SIM) {
        s_last_hil_tick = xTaskGetTickCount();
        /* HIL simulation uses host-injected sensor data, so move out of CALIBRATING to DISARMED */
        if (s_state == FC_STATE_CALIBRATING) {
            s_state = FC_STATE_DISARMED;
        }
    } else if (mode == CTRL_MODE_REAL_IMU) {
        /* Switching mode always drops ARMED back to DISARMED for safety */
        if (s_state == FC_STATE_ARMED) {
            s_state = s_imu_cal_done ? FC_STATE_DISARMED : FC_STATE_CALIBRATING;
        }
    }
    sync_status_locked();
    taskEXIT_CRITICAL();
    flight_ctrl_reset_state();
}

ctrl_mode_t flight_ctrl_get_mode(void)
{
    return s_mode;
}

bool flight_ctrl_set_pid(const ctrl_pid_params_t *params)
{
    if (params == NULL) {
        return false;
    }
    if (!isfinite(params->kp_angle) || params->kp_angle < 0.0f || params->kp_angle > 50.0f ||
        !isfinite(params->kp_rate)  || params->kp_rate  < 0.0f || params->kp_rate  > 1.0f  ||
        !isfinite(params->ki_rate)  || params->ki_rate  < 0.0f || params->ki_rate  > 2.0f  ||
        !isfinite(params->kd_rate)  || params->kd_rate  < 0.0f || params->kd_rate  > 0.1f  ||
        !isfinite(params->max_rate_dps) || params->max_rate_dps < 10.0f || params->max_rate_dps > 1000.0f) {
        return false;
    }

    taskENTER_CRITICAL();
    s_pid = *params;
    taskEXIT_CRITICAL();
    return true;
}

void flight_ctrl_get_pid(ctrl_pid_params_t *out_params)
{
    if (out_params == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    *out_params = s_pid;
    taskEXIT_CRITICAL();
}

void flight_ctrl_hil_step(const hil_step_req_t *req, hil_step_rsp_t *rsp)
{
    if (req == NULL || rsp == NULL) {
        return;
    }

    if (s_mode != CTRL_MODE_HIL_SIM) {
        flight_ctrl_set_mode(CTRL_MODE_HIL_SIM);
    }
    s_last_hil_tick = xTaskGetTickCount();

    if ((req->flags & 0x01U) != 0U) {
        flight_ctrl_reset_state();
    }

    uint32_t cyc_start = DWT->CYCCNT;

    s_last_target_deg = req->target_deg;
    s_last_angle_deg  = req->meas_angle;
    s_last_rate_dps   = req->meas_rate;

    /* Extreme tilt rollover check while ARMED */
    if (s_state == FC_STATE_ARMED) {
        if (!isfinite(req->meas_angle) || fabsf(req->meas_angle) > CTRL_TILT_LIMIT_DEG) {
            flight_ctrl_trip_fault(FC_FAULT_TILT_LIMIT);
        }
    }

    /* Safety interlock: zero output unless explicitly ARMED */
    if (s_state != FC_STATE_ARMED) {
        uint32_t calc_us = (DWT->CYCCNT - cyc_start) / 72U;
        rsp->seq         = req->seq;
        rsp->u_cmd       = 0.0f;
        rsp->rate_sp     = 0.0f;
        rsp->p_term      = 0.0f;
        rsp->i_term      = 0.0f;
        rsp->mcu_calc_us = calc_us;
        s_status.hil_step_cnt++;
        s_status.hil_calc_us_last = calc_us;
        s_status.last_u_cmd       = 0.0f;
        return;
    }

    float dt = req->dt_s;
    if (!isfinite(dt) || dt < 0.0005f || dt > 0.05f) {
        dt = 0.005f;
    }

    ctrl_pid_params_t g;
    taskENTER_CRITICAL();
    g = s_pid;
    taskEXIT_CRITICAL();

    /* 1. Outer Angle Loop (P with angular rate limit) */
    float angle_err = req->target_deg - req->meas_angle;
    float rate_sp   = clampf(g.kp_angle * angle_err, -g.max_rate_dps, g.max_rate_dps);

    /* 2. Inner Angular Rate Loop (PID: D-on-measurement + LPF + Conditional Anti-Windup) */
    float rate_err = rate_sp - req->meas_rate;
    float p_term   = g.kp_rate * rate_err;

    float d_term = 0.0f;
    if (s_has_prev_rate) {
        float d_meas = -(req->meas_rate - s_prev_rate) / dt;
        s_d_filt = s_d_filt + CTRL_D_LPF_ALPHA * (d_meas - s_d_filt);
        d_term   = g.kd_rate * s_d_filt;
    } else {
        s_d_filt = 0.0f;
        s_has_prev_rate = 1U;
    }
    s_prev_rate = req->meas_rate;

    float u_unsat = p_term + s_i_term + d_term;
    bool pushing_high = (u_unsat >= CTRL_U_LIMIT) && (rate_err > 0.0f);
    bool pushing_low  = (u_unsat <= -CTRL_U_LIMIT) && (rate_err < 0.0f);
    if (!pushing_high && !pushing_low) {
        s_i_term = clampf(s_i_term + g.ki_rate * rate_err * dt, -CTRL_I_LIMIT, CTRL_I_LIMIT);
    }

    float u_cmd = clampf(p_term + s_i_term + d_term, -CTRL_U_LIMIT, CTRL_U_LIMIT);
    uint32_t calc_us = (DWT->CYCCNT - cyc_start) / 72U;

    rsp->seq         = req->seq;
    rsp->u_cmd       = u_cmd;
    rsp->rate_sp     = rate_sp;
    rsp->p_term      = p_term;
    rsp->i_term      = s_i_term;
    rsp->mcu_calc_us = calc_us;

    s_status.hil_step_cnt++;
    s_status.hil_calc_us_last = calc_us;
    if (calc_us > s_status.hil_calc_us_max) {
        s_status.hil_calc_us_max = calc_us;
    }
    s_status.last_u_cmd = u_cmd;
}

void flight_ctrl_check_real_imu_safety(float roll_deg, float pitch_deg, uint32_t consecutive_i2c_errs)
{
    if (consecutive_i2c_errs >= CTRL_IMU_ERR_THRESHOLD) {
        flight_ctrl_trip_fault(FC_FAULT_IMU_OFFLINE);
        return;
    }
    if (s_state == FC_STATE_ARMED) {
        if (fabsf(roll_deg) > CTRL_TILT_LIMIT_DEG || fabsf(pitch_deg) > CTRL_TILT_LIMIT_DEG) {
            flight_ctrl_trip_fault(FC_FAULT_TILT_LIMIT);
        }
    }
}

void flight_ctrl_failsafe_check(void)
{
    if (s_mode != CTRL_MODE_HIL_SIM || s_state != FC_STATE_ARMED) {
        return;
    }

    TickType_t now = xTaskGetTickCount();
    if ((now - s_last_hil_tick) > pdMS_TO_TICKS(CTRL_HIL_TIMEOUT_MS)) {
        flight_ctrl_trip_fault(FC_FAULT_LINK_TIMEOUT);
    }
}

void flight_ctrl_get_status(ctrl_status_t *out_status)
{
    if (out_status == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    sync_status_locked();
    *out_status = s_status;
    taskEXIT_CRITICAL();
}
