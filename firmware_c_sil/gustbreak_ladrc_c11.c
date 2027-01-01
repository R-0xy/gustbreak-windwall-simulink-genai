/*============================================================================
 * GustBreak Embedded C11 Flight Controller Implementation (Zero Allocation)
 *
 * Uses exact discrete pole placement for both translational and rotational
 * LESO channels:
 *     beta = expf(-wo * dt)
 *     l1   = 1 - beta^2
 *     l2   = (1 - beta)^2 / dt
 * Guaranteed Schur-stable for all wo > 0, dt > 0, identical to madflight
 * LadrcCore.h and mirrored in Simulink Flight_Controller_Bank (Mode 4).
 *===========================================================================*/

#include "gustbreak_ladrc_c11.h"
#include <math.h>

static inline float clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline void mat4_vec4(const float M[16], const float v[4], float out[4]) {
    for (int r = 0; r < 4; ++r) {
        out[r] = M[4 * r + 0] * v[0] + M[4 * r + 1] * v[1]
               + M[4 * r + 2] * v[2] + M[4 * r + 3] * v[3];
    }
}

void gb_ladrc_init(gb_ladrc_state_t *st, const gb_ladrc_params_t *p,
                   const float init_vel[3], const float init_omega[3],
                   const float init_wrench[4]) {
    float dt = (p->dt > 1e-6f) ? p->dt : (1.0f / 120.0f);
    float wp = p->wo_pos;
    float max_w = 0.45f / dt;
    if (wp > max_w) wp = max_w;
    if (wp < 0.0f) wp = 0.0f;

    float beta_p = expf(-wp * dt);
    float omb_p = 1.0f - beta_p;
    st->l1_pos = 1.0f - beta_p * beta_p;
    st->l2_pos = (omb_p * omb_p) / dt;

    for (int i = 0; i < 3; ++i) {
        float wa = p->wo_rate[i];
        if (wa > max_w) wa = max_w;
        if (wa < 0.0f) wa = 0.0f;
        float beta_a = expf(-wa * dt);
        float omb_a = 1.0f - beta_a;
        st->l1_rate[i] = 1.0f - beta_a * beta_a;
        st->l2_rate[i] = (omb_a * omb_a) / dt;

        st->pos_int[i] = 0.0f;
        st->v_hat[i] = init_vel[i];
        st->d_acc[i] = 0.0f;
        st->w_hat[i] = init_omega[i];
        st->d_ang[i] = 0.0f;
    }
    for (int i = 0; i < 4; ++i) {
        st->prev_wrench[i] = init_wrench[i];
    }
}

void gb_ladrc_step(gb_ladrc_state_t *st, const gb_ladrc_params_t *p,
                   const gb_ladrc_input_t *in, gb_ladrc_output_t *out) {
    const float dt = p->dt;
    const float m = p->m;
    const float g = p->g;
    const float J[3] = {p->Ixx, p->Iyy, p->Izz};
    const float J_inv[3] = {1.0f / p->Ixx, 1.0f / p->Iyy, 1.0f / p->Izz};

    /* 1. Normalize Hamilton scalar-first quaternion & compute R(q) */
    float qn_norm = sqrtf(in->quat[0] * in->quat[0] + in->quat[1] * in->quat[1]
                        + in->quat[2] * in->quat[2] + in->quat[3] * in->quat[3]);
    if (qn_norm < 1e-9f) qn_norm = 1.0f;
    float qw = in->quat[0] / qn_norm;
    float qx = in->quat[1] / qn_norm;
    float qy = in->quat[2] / qn_norm;
    float qz = in->quat[3] / qn_norm;

    float R[3][3];
    R[0][0] = 1.0f - 2.0f * (qy * qy + qz * qz);
    R[0][1] = 2.0f * (qx * qy - qw * qz);
    R[0][2] = 2.0f * (qx * qz + qw * qy);
    R[1][0] = 2.0f * (qx * qy + qw * qz);
    R[1][1] = 1.0f - 2.0f * (qx * qx + qz * qz);
    R[1][2] = 2.0f * (qy * qz - qw * qx);
    R[2][0] = 2.0f * (qx * qz - qw * qy);
    R[2][1] = 2.0f * (qy * qz + qw * qx);
    R[2][2] = 1.0f - 2.0f * (qx * qx + qy * qy);

    float b3[3] = {R[0][2], R[1][2], R[2][2]};

    /* Gyroscopic coupling omega x (J * omega) */
    float Jw[3] = {J[0] * in->omega_body[0], J[1] * in->omega_body[1], J[2] * in->omega_body[2]};
    float gyro[3] = {
        in->omega_body[1] * Jw[2] - in->omega_body[2] * Jw[1],
        in->omega_body[2] * Jw[0] - in->omega_body[0] * Jw[2],
        in->omega_body[0] * Jw[1] - in->omega_body[1] * Jw[0]
    };

    /* 2. Exact Discrete Pole-Placement Dual-Channel LESO (Schur-stable) */
    if (p->enable_dob != 0) {
        /* 2a. Translational world-frame LESO */
        float a_nom[3] = {
            (st->prev_wrench[0] / m) * b3[0],
            (st->prev_wrench[0] / m) * b3[1],
            (st->prev_wrench[0] / m) * b3[2] - g
        };
        for (int i = 0; i < 3; ++i) {
            float v_pred = st->v_hat[i] + dt * (st->d_acc[i] + a_nom[i]);
            float innov = in->vel[i] - v_pred;
            st->v_hat[i] = v_pred + st->l1_pos * innov;
            st->d_acc[i] = clampf(st->d_acc[i] + st->l2_pos * innov,
                                  -p->max_d_acc[i], p->max_d_acc[i]);
        }

        /* 2b. Rotational body-frame LADRC LESO (exact LadrcAxis::step form) */
        for (int i = 0; i < 3; ++i) {
            float alpha_nom = J_inv[i] * (st->prev_wrench[i + 1] - gyro[i]);
            float w_pred = st->w_hat[i] + dt * (st->d_ang[i] + alpha_nom);
            float innov = in->omega_body[i] - w_pred;
            st->w_hat[i] = w_pred + st->l1_rate[i] * innov;
            st->d_ang[i] = clampf(st->d_ang[i] + st->l2_rate[i] * innov,
                                  -p->max_d_ang[i], p->max_d_ang[i]);
        }
    } else {
        for (int i = 0; i < 3; ++i) {
            st->v_hat[i] = in->vel[i];
            st->d_acc[i] = 0.0f;
            st->w_hat[i] = in->omega_body[i];
            st->d_ang[i] = 0.0f;
        }
    }

    /* 3. Upright-gated position integral */
    float pos_err[3] = {
        in->pos_ref[0] - in->pos[0],
        in->pos_ref[1] - in->pos[1],
        in->pos_ref[2] - in->pos[2]
    };
    float err_norm = sqrtf(pos_err[0] * pos_err[0] + pos_err[1] * pos_err[1] + pos_err[2] * pos_err[2]);
    if (b3[2] > 0.82f && err_norm < 0.55f) {
        for (int i = 0; i < 3; ++i) {
            st->pos_int[i] = clampf(st->pos_int[i] + dt * pos_err[i],
                                    -p->int_limit[i], p->int_limit[i]);
        }
    }

    /* 4. Outer Geometric SE(3) desired acceleration with translational LESO cancellation */
    float a_des[3];
    for (int i = 0; i < 3; ++i) {
        a_des[i] = p->kp_pos[i] * pos_err[i]
                 + p->ki_pos[i] * st->pos_int[i]
                 + p->kd_pos[i] * (in->vel_ref[i] - in->vel[i])
                 + in->acc_ref[i]
                 + ((i == 2) ? g : 0.0f)
                 - st->d_acc[i];
    }
    if (a_des[2] < 0.25f * g) a_des[2] = 0.25f * g;

    float h_norm = hypotf(a_des[0], a_des[1]);
    float max_h = a_des[2] * tanf(p->max_tilt_rad);
    if (h_norm > max_h && h_norm > 1e-9f) {
        float sc = max_h / h_norm;
        a_des[0] *= sc;
        a_des[1] *= sc;
    }

    float f_des[3] = {m * a_des[0], m * a_des[1], m * a_des[2]};
    float T_des = f_des[0] * b3[0] + f_des[1] * b3[1] + f_des[2] * b3[2];
    if (T_des < 0.0f) T_des = 0.0f;

    /* Desired orthonormal frame R_d on SO(3) */
    float f_norm = sqrtf(f_des[0] * f_des[0] + f_des[1] * f_des[1] + f_des[2] * f_des[2]);
    if (f_norm < 1e-9f) f_norm = 1e-9f;
    float b3_d[3] = {f_des[0] / f_norm, f_des[1] / f_norm, f_des[2] / f_norm};
    float b1_c[3] = {cosf(in->yaw_ref), sinf(in->yaw_ref), 0.0f};
    float b2_raw[3] = {
        b3_d[1] * b1_c[2] - b3_d[2] * b1_c[1],
        b3_d[2] * b1_c[0] - b3_d[0] * b1_c[2],
        b3_d[0] * b1_c[1] - b3_d[1] * b1_c[0]
    };
    float b2_norm = sqrtf(b2_raw[0] * b2_raw[0] + b2_raw[1] * b2_raw[1] + b2_raw[2] * b2_raw[2]);
    float b2_d[3];
    if (b2_norm < 1e-6f) {
        b2_d[0] = 0.0f; b2_d[1] = 1.0f; b2_d[2] = 0.0f;
    } else {
        b2_d[0] = b2_raw[0] / b2_norm;
        b2_d[1] = b2_raw[1] / b2_norm;
        b2_d[2] = b2_raw[2] / b2_norm;
    }
    float b1_d[3] = {
        b2_d[1] * b3_d[2] - b2_d[2] * b3_d[1],
        b2_d[2] * b3_d[0] - b2_d[0] * b3_d[2],
        b2_d[0] * b3_d[1] - b2_d[1] * b3_d[0]
    };

    /* R_err = R_d^T * R */
    float R_d[3][3] = {
        {b1_d[0], b2_d[0], b3_d[0]},
        {b1_d[1], b2_d[1], b3_d[1]},
        {b1_d[2], b2_d[2], b3_d[2]}
    };
    float R_err[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            R_err[i][j] = R_d[0][i] * R[0][j] + R_d[1][i] * R[1][j] + R_d[2][i] * R[2][j];
        }
    }

    /* Exact Geodesic SO(3) log error (global on SO(3), zero 180-deg slowdown) */
    float tr = R_err[0][0] + R_err[1][1] + R_err[2][2];
    float cos_th = clampf(0.5f * (tr - 1.0f), -1.0f, 1.0f);
    float theta_e = acosf(cos_th);
    float e_vee[3] = {
        0.5f * (R_err[2][1] - R_err[1][2]),
        0.5f * (R_err[0][2] - R_err[2][0]),
        0.5f * (R_err[1][0] - R_err[0][1])
    };
    float e_R[3];
    if (theta_e < 1e-4f) {
        e_R[0] = e_vee[0]; e_R[1] = e_vee[1]; e_R[2] = e_vee[2];
    } else if (theta_e > 3.14159265f - 0.08f) {
        float evn = sqrtf(e_vee[0] * e_vee[0] + e_vee[1] * e_vee[1] + e_vee[2] * e_vee[2]);
        if (evn > 1e-4f) {
            e_R[0] = theta_e * (e_vee[0] / evn);
            e_R[1] = theta_e * (e_vee[1] / evn);
            e_R[2] = theta_e * (e_vee[2] / evn);
        } else {
            e_R[0] = theta_e; e_R[1] = 0.0f; e_R[2] = 0.0f;
        }
    } else {
        float scale = theta_e / sinf(theta_e);
        e_R[0] = scale * e_vee[0];
        e_R[1] = scale * e_vee[1];
        e_R[2] = scale * e_vee[2];
    }

    /* Tilt-prioritized recovery while inverted */
    float upright_blend = 1.0f;
    if (p->enable_tilt_priority != 0) {
        upright_blend = clampf((b3[2] - 0.1f) / 0.6f, 0.0f, 1.0f);
        e_R[2] *= upright_blend;
        if (b3[2] < 0.05f) {
            float t_cap = 0.25f * m * g;
            if (T_des > t_cap) T_des = t_cap;
        }
    }

    /* 5. Inner LADRC Angular-Rate Law: w_cmd = -k_att * e_R, tau = J*(wc*(w_cmd - w_hat) - d_ang) + gyro */
    float tau_des[3];
    for (int i = 0; i < 3; ++i) {
        float w_cmd = -p->k_att[i] * e_R[i];
        float alpha_cmd = p->wc_rate[i] * (w_cmd - st->w_hat[i]) - upright_blend * st->d_ang[i];
        tau_des[i] = J[i] * alpha_cmd + gyro[i];
    }
    if (p->enable_tilt_priority != 0) {
        float max_tau_z = 0.28f * (2.0f * p->km * p->max_rpm_sq);
        tau_des[2] = clampf(tau_des[2], -max_tau_z, max_tau_z);
    }

    float wrench_des[4] = {T_des, tau_des[0], tau_des[1], tau_des[2]};

    /* 6. X-Frame Motor Allocation + Attitude-Priority Airmode Desaturation + Saturation */
    float rpm_sq[4];
    mat4_vec4(p->alloc_inv, wrench_des, rpm_sq);

    if (p->enable_airmode != 0) {
        float hi = rpm_sq[0], lo = rpm_sq[0];
        for (int i = 1; i < 4; ++i) {
            if (rpm_sq[i] > hi) hi = rpm_sq[i];
            if (rpm_sq[i] < lo) lo = rpm_sq[i];
        }
        if (hi > p->max_rpm_sq) {
            float over = hi - p->max_rpm_sq;
            float shift = over;
            float alt = hi - 0.5f * p->max_rpm_sq;
            if (alt < 0.0f) alt = 0.0f;
            float shifted_max = -1e30f;
            for (int i = 0; i < 4; ++i) {
                float v = rpm_sq[i] - over;
                if (v > shifted_max) shifted_max = v;
            }
            if (shifted_max <= 0.0f && alt < shift) shift = alt;
            for (int i = 0; i < 4; ++i) rpm_sq[i] -= shift;
        } else if (lo < 0.0f) {
            float boost = -lo;
            float room = p->max_rpm_sq - hi;
            if (room < 0.0f) room = 0.0f;
            if (room < boost) boost = room;
            for (int i = 0; i < 4; ++i) rpm_sq[i] += boost;
        }
    }

    for (int i = 0; i < 4; ++i) {
        rpm_sq[i] = clampf(rpm_sq[i], 0.0f, p->max_rpm_sq);
        out->rpm_cmd[i] = sqrtf(rpm_sq[i]);
    }

    /* 7. Realizable Post-Saturation Wrench Feedback (Anti-Windup) */
    mat4_vec4(p->alloc_mat, rpm_sq, out->wrench_app);
    for (int i = 0; i < 4; ++i) {
        st->prev_wrench[i] = (p->enable_antiwindup != 0) ? out->wrench_app[i] : wrench_des[i];
    }

    for (int i = 0; i < 3; ++i) {
        out->f_hat[i] = m * st->d_acc[i];
        out->tau_hat[i] = J[i] * st->d_ang[i];
    }
}
