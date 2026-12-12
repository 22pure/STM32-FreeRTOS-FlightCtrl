/**
 * @file    flight_ctrl.h
 * @brief   4-state safety lifecycle + Cascaded Angle/Rate PID flight controller + HIL & Failsafe
 */

#ifndef FLIGHT_CTRL_H
#define FLIGHT_CTRL_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CTRL_TILT_LIMIT_DEG     55.0f   /* Hard safety tilt limit (deg): trips FAILSAFE latch */

typedef enum {
    CTRL_MODE_REAL_IMU = 0U, /* MPU6050 200Hz real sensor + 50Hz VOFA+ telemetry */
    CTRL_MODE_HIL_SIM  = 1U, /* 921600bps binary CRC16 Hardware-in-the-Loop mode */
    CTRL_MODE_SILENT   = 2U  /* Mute ASCII telemetry (used automatically during binary commands) */
} ctrl_mode_t;

/* 4-state industrial flight controller safety state machine */
typedef enum {
    FC_STATE_CALIBRATING = 0U, /* Startup gyro bias calibration (arming blocked, output = 0) */
    FC_STATE_DISARMED    = 1U, /* Safe standby state (output locked to 0) */
    FC_STATE_ARMED       = 2U, /* Closed-loop active state */
    FC_STATE_FAILSAFE    = 3U  /* Fault-latched safe state (output = 0 until explicit CLEAR_FAULT) */
} fc_state_t;

/* Latched fault reason codes */
typedef enum {
    FC_FAULT_NONE         = 0U,
    FC_FAULT_TILT_LIMIT   = 1U, /* |angle| > 55 deg rollover protection */
    FC_FAULT_LINK_TIMEOUT = 2U, /* HIL link silent > 500 ms while ARMED */
    FC_FAULT_IMU_OFFLINE  = 3U  /* MPU6050 I2C consecutive read failures */
} fc_fault_t;

/* Sub-commands for PROTO_CMD_ARM_CTL (0x07) */
typedef enum {
    FC_ARM_OP_GET_STATE   = 0U,
    FC_ARM_OP_ARM         = 1U,
    FC_ARM_OP_DISARM      = 2U,
    FC_ARM_OP_CLEAR_FAULT = 3U
} fc_arm_op_t;

typedef struct __attribute__((packed)) {
    uint8_t ok;         /* 1 = transition accepted, 0 = rejected by safety interlock */
    uint8_t state;      /* Current fc_state_t */
    uint8_t fault_code; /* Current fc_fault_t */
    uint8_t mode;       /* Current ctrl_mode_t */
} fc_arm_rsp_t;

typedef struct __attribute__((packed)) {
    float kp_angle;      /* Outer angle loop P gain: (deg/s) / deg */
    float kp_rate;       /* Inner rate loop P gain: u / (deg/s) */
    float ki_rate;       /* Inner rate loop I gain: u / deg */
    float kd_rate;       /* Inner rate loop D gain: u / (deg/s^2) */
    float max_rate_dps;  /* Outer loop angular rate clamp (deg/s) */
} ctrl_pid_params_t;

typedef struct __attribute__((packed)) {
    uint32_t seq;        /* HIL simulation step index */
    float    target_deg; /* Reference pitch/roll angle (deg) */
    float    meas_angle; /* Simulated sensor angle (deg) */
    float    meas_rate;  /* Simulated gyro angular rate (deg/s) */
    float    dt_s;       /* Fixed simulation step (s), e.g. 0.005f */
    uint32_t flags;      /* bit0: reset PID internal state before stepping */
} hil_step_req_t;

typedef struct __attribute__((packed)) {
    uint32_t seq;         /* Echoed simulation step index */
    float    u_cmd;       /* Normalized control output [-1.0, +1.0] (0 when not ARMED) */
    float    rate_sp;     /* Outer loop target rate (deg/s) */
    float    p_term;      /* Inner loop P contribution */
    float    i_term;      /* Inner loop I contribution */
    uint32_t mcu_calc_us; /* Cortex-M3 DWT measured compute time (us) */
} hil_step_rsp_t;

typedef struct {
    uint8_t  mode;
    uint8_t  state;
    uint8_t  fault_code;
    uint8_t  failsafe_active;
    uint32_t hil_step_cnt;
    uint32_t hil_calc_us_last;
    uint32_t hil_calc_us_max;
    uint32_t failsafe_trips;
    float    last_u_cmd;
} ctrl_status_t;

void        flight_ctrl_init(void);
void        flight_ctrl_reset_state(void);
void        flight_ctrl_set_mode(ctrl_mode_t mode);
ctrl_mode_t flight_ctrl_get_mode(void);

/* Lifecycle & safety state machine APIs */
void        flight_ctrl_notify_calibrated(void);
fc_state_t  flight_ctrl_get_state(void);
fc_fault_t  flight_ctrl_get_fault(void);
bool        flight_ctrl_arm(void);
bool        flight_ctrl_disarm(void);
bool        flight_ctrl_clear_fault(void);
void        flight_ctrl_trip_fault(fc_fault_t fault);
void        flight_ctrl_check_real_imu_safety(float roll_deg, float pitch_deg, uint32_t consecutive_i2c_errs);

bool        flight_ctrl_set_pid(const ctrl_pid_params_t *params);
void        flight_ctrl_get_pid(ctrl_pid_params_t *out_params);
void        flight_ctrl_hil_step(const hil_step_req_t *req, hil_step_rsp_t *rsp);
void        flight_ctrl_failsafe_check(void);
void        flight_ctrl_get_status(ctrl_status_t *out_status);

#ifdef __cplusplus
}
#endif

#endif /* FLIGHT_CTRL_H */
