/*============================================================================
 * GustBreak Embedded C11 Flight Controller Core (Zero Heap, Float32)
 *
 * Implements:
 *   1. Exact Discrete-Time Pole-Placement LADRC / LESO Inner Angular-Rate
 *      Loop (ported from madflight-gustlab LadrcCore, MIT License)
 *   2. Outer-Loop Singularity-Free Geometric SE(3) Position + Translational
 *      LESO + Tilt-Prioritized Yaw Blending + Airmode Desaturation
 *   3. Post-Saturation Realizable-Wrench Anti-Windup Feedback
 *
 * Standard: ISO C11 (compatible with STM32CubeHAL, ESP32-S3, RP2040, and
 *           Simulink C Caller / host SIL verification).
 *===========================================================================*/

#ifndef GUSTBREAK_LADRC_C11_H
#define GUSTBREAK_LADRC_C11_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* Plant physical parameters (SI units, float32) */
    float m;              /* Mass [kg] */
    float g;              /* Gravity [m/s^2] */
    float Ixx, Iyy, Izz;  /* Principal inertias [kg*m^2] */
    float km;             /* Rotor drag torque coeff [N*m/RPM^2] */
    float max_rpm_sq;     /* Max rotor RPM^2 */
    float alloc_mat[16];  /* Row-major 4x4 A: wrench = A * rpm_sq */
    float alloc_inv[16];  /* Row-major 4x4 A^-1: rpm_sq = A^-1 * wrench */

    /* Control & observer parameters */
    float dt;             /* Discrete tick period [s] (1/120 s) */
    float kp_pos[3];      /* Outer position P gains */
    float ki_pos[3];      /* Outer position I gains */
    float kd_pos[3];      /* Outer position D gains */
    float int_limit[3];   /* Position integral clamp */
    float k_att[3];       /* Geometric SO(3) attitude -> rate P gains [1/s] */
    float wc_rate[3];     /* LADRC closed-loop rate bandwidth [rad/s] */
    float wo_rate[3];     /* Rotational discrete LESO bandwidth [rad/s] */
    float wo_pos;         /* Translational discrete LESO bandwidth [rad/s] */
    float max_tilt_rad;   /* Tilt clamp [rad] */
    float max_d_acc[3];   /* Translational disturbance acc clamp [m/s^2] */
    float max_d_ang[3];   /* Rotational disturbance ang-acc clamp [rad/s^2] */
    int32_t enable_dob;          /* 1 = enable dual LESO, 0 = disable */
    int32_t enable_antiwindup;   /* 1 = realizable wrench feedback */
    int32_t enable_airmode;      /* 1 = attitude-priority Airmode desaturation */
    int32_t enable_tilt_priority;/* 1 = tilt-prioritized yaw blending + thrust cap */
} gb_ladrc_params_t;

typedef struct {
    /* Precomputed exact discrete pole-placement gains (beta = exp(-wo * dt)) */
    float l1_pos, l2_pos;
    float l1_rate[3], l2_rate[3];

    /* Persistent discrete states */
    float pos_int[3];
    float v_hat[3];
    float d_acc[3];
    float w_hat[3];
    float d_ang[3];
    float prev_wrench[4]; /* [T, tau_x, tau_y, tau_z] */
} gb_ladrc_state_t;

typedef struct {
    float pos_ref[3];
    float vel_ref[3];
    float acc_ref[3];
    float yaw_ref;
    float pos[3];
    float vel[3];
    float quat[4];        /* Hamilton scalar-first [qw, qx, qy, qz] */
    float omega_body[3];  /* Body rates [rad/s] */
} gb_ladrc_input_t;

typedef struct {
    float rpm_cmd[4];     /* Saturated rotor RPM commands */
    float f_hat[3];       /* Estimated world-frame wind force [N] */
    float tau_hat[3];     /* Estimated body-frame wind torque [N*m] */
    float wrench_app[4];  /* Realizable post-saturation wrench */
} gb_ladrc_output_t;

void gb_ladrc_init(gb_ladrc_state_t *st, const gb_ladrc_params_t *p,
                   const float init_vel[3], const float init_omega[3],
                   const float init_wrench[4]);

void gb_ladrc_step(gb_ladrc_state_t *st, const gb_ladrc_params_t *p,
                   const gb_ladrc_input_t *in, gb_ladrc_output_t *out);

#ifdef __cplusplus
}
#endif

#endif /* GUSTBREAK_LADRC_C11_H */
