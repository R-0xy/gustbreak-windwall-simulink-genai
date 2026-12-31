/*============================================================================
 * GustBreak C11 Software-in-the-Loop (SIL) Verification Harness
 *
 * Compiles with standard C11 (clang/gcc -O2 -Wall -Wextra -Werror).
 * Usage:
 *   ./gustbreak_sil_runner <params.txt> <telemetry_in.csv> <sil_out.csv>
 *
 * Executes the exact embedded C11 flight controller on logged Simulink
 * telemetry frames and records:
 *   - Bit-exact float32 rotor RPM commands (rpm1..rpm4)
 *   - Embedded LESO disturbance estimates (f_hat_x..z, tau_hat_x..z)
 *   - Real per-tick wall-clock execution latency [microseconds] (WCET audit)
 *===========================================================================*/

#include "gustbreak_ladrc_c11.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static double now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e6 + (double)ts.tv_nsec * 1e-3;
}

static int load_params(const char *path, gb_ladrc_params_t *p,
                       float init_vel[3], float init_omega[3], float init_wrench[4]) {
    FILE *fp = fopen(path, "r");
    if (!fp) return -1;
    char key[64];
    float vals[16];
    char line[512];
    while (fgets(line, sizeof(line), fp)) {
        if (line[0] == '#' || line[0] == '\n' || line[0] == '\r') continue;
        int n = sscanf(line,
            "%63s %f %f %f %f %f %f %f %f %f %f %f %f %f %f %f %f",
            key, &vals[0], &vals[1], &vals[2], &vals[3],
            &vals[4], &vals[5], &vals[6], &vals[7],
            &vals[8], &vals[9], &vals[10], &vals[11],
            &vals[12], &vals[13], &vals[14], &vals[15]);
        if (n < 2) continue;
        if (strcmp(key, "m") == 0) p->m = vals[0];
        else if (strcmp(key, "g") == 0) p->g = vals[0];
        else if (strcmp(key, "I") == 0) { p->Ixx = vals[0]; p->Iyy = vals[1]; p->Izz = vals[2]; }
        else if (strcmp(key, "km") == 0) p->km = vals[0];
        else if (strcmp(key, "max_rpm_sq") == 0) p->max_rpm_sq = vals[0];
        else if (strcmp(key, "alloc_mat") == 0) { for (int i = 0; i < 16; ++i) p->alloc_mat[i] = vals[i]; }
        else if (strcmp(key, "alloc_inv") == 0) { for (int i = 0; i < 16; ++i) p->alloc_inv[i] = vals[i]; }
        else if (strcmp(key, "dt") == 0) p->dt = vals[0];
        else if (strcmp(key, "kp_pos") == 0) { for (int i = 0; i < 3; ++i) p->kp_pos[i] = vals[i]; }
        else if (strcmp(key, "ki_pos") == 0) { for (int i = 0; i < 3; ++i) p->ki_pos[i] = vals[i]; }
        else if (strcmp(key, "kd_pos") == 0) { for (int i = 0; i < 3; ++i) p->kd_pos[i] = vals[i]; }
        else if (strcmp(key, "int_limit") == 0) { for (int i = 0; i < 3; ++i) p->int_limit[i] = vals[i]; }
        else if (strcmp(key, "k_att") == 0) { for (int i = 0; i < 3; ++i) p->k_att[i] = vals[i]; }
        else if (strcmp(key, "wc_rate") == 0) { for (int i = 0; i < 3; ++i) p->wc_rate[i] = vals[i]; }
        else if (strcmp(key, "wo_rate") == 0) { for (int i = 0; i < 3; ++i) p->wo_rate[i] = vals[i]; }
        else if (strcmp(key, "wo_pos") == 0) p->wo_pos = vals[0];
        else if (strcmp(key, "max_tilt_rad") == 0) p->max_tilt_rad = vals[0];
        else if (strcmp(key, "max_d_acc") == 0) { for (int i = 0; i < 3; ++i) p->max_d_acc[i] = vals[i]; }
        else if (strcmp(key, "max_d_ang") == 0) { for (int i = 0; i < 3; ++i) p->max_d_ang[i] = vals[i]; }
        else if (strcmp(key, "flags") == 0) {
            p->enable_dob = (int32_t)vals[0];
            p->enable_antiwindup = (int32_t)vals[1];
            p->enable_airmode = (int32_t)vals[2];
        }
        else if (strcmp(key, "init_vel") == 0) { for (int i = 0; i < 3; ++i) init_vel[i] = vals[i]; }
        else if (strcmp(key, "init_omega") == 0) { for (int i = 0; i < 3; ++i) init_omega[i] = vals[i]; }
        else if (strcmp(key, "init_wrench") == 0) { for (int i = 0; i < 4; ++i) init_wrench[i] = vals[i]; }
    }
    fclose(fp);
    return 0;
}

int main(int argc, char **argv) {
    if (argc != 4) {
        fprintf(stderr, "Usage: %s <params.txt> <telemetry_in.csv> <sil_out.csv>\n", argv[0]);
        return 1;
    }

    gb_ladrc_params_t params;
    memset(&params, 0, sizeof(params));
    float init_vel[3] = {0}, init_omega[3] = {0}, init_wrench[4] = {0};

    if (load_params(argv[1], &params, init_vel, init_omega, init_wrench) != 0) {
        fprintf(stderr, "ERROR: Failed to read params file: %s\n", argv[1]);
        return 2;
    }

    FILE *fin = fopen(argv[2], "r");
    FILE *fout = fopen(argv[3], "w");
    if (!fin || !fout) {
        fprintf(stderr, "ERROR: Failed to open input/output CSV.\n");
        if (fin) fclose(fin);
        if (fout) fclose(fout);
        return 3;
    }

    gb_ladrc_state_t st;
    gb_ladrc_init(&st, &params, init_vel, init_omega, init_wrench);

    fprintf(fout, "t,rpm1,rpm2,rpm3,rpm4,f_hat_x,f_hat_y,f_hat_z,tau_hat_x,tau_hat_y,tau_hat_z,tick_us\n");

    char line[1024];
    /* Skip header row */
    if (!fgets(line, sizeof(line), fin)) {
        fclose(fin); fclose(fout);
        return 4;
    }

    long count = 0;
    double sum_us = 0.0, max_us = 0.0;
    while (fgets(line, sizeof(line), fin)) {
        double t_s = 0.0;
        gb_ladrc_input_t in;
        int parsed = sscanf(line,
            "%lf,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f",
            &t_s,
            &in.pos_ref[0], &in.pos_ref[1], &in.pos_ref[2],
            &in.vel_ref[0], &in.vel_ref[1], &in.vel_ref[2],
            &in.acc_ref[0], &in.acc_ref[1], &in.acc_ref[2],
            &in.yaw_ref,
            &in.pos[0], &in.pos[1], &in.pos[2],
            &in.vel[0], &in.vel[1], &in.vel[2],
            &in.quat[0], &in.quat[1], &in.quat[2], &in.quat[3],
            &in.omega_body[0], &in.omega_body[1], &in.omega_body[2]);
        if (parsed != 24) continue;

        gb_ladrc_output_t out;
        double t0 = now_us();
        gb_ladrc_step(&st, &params, &in, &out);
        double dt_us = now_us() - t0;

        sum_us += dt_us;
        if (dt_us > max_us) max_us = dt_us;
        count++;

        fprintf(fout, "%.6f,%.6f,%.6f,%.6f,%.6f,%.8f,%.8f,%.8f,%.9f,%.9f,%.9f,%.4f\n",
                t_s,
                out.rpm_cmd[0], out.rpm_cmd[1], out.rpm_cmd[2], out.rpm_cmd[3],
                out.f_hat[0], out.f_hat[1], out.f_hat[2],
                out.tau_hat[0], out.tau_hat[1], out.tau_hat[2],
                dt_us);
    }

    fclose(fin);
    fclose(fout);
    double mean_us = (count > 0) ? (sum_us / (double)count) : 0.0;
    printf("C11 SIL COMPLETED: ticks=%ld, mean_tick_us=%.4f, max_tick_us=%.4f, cpu_budget_120Hz_pct=%.4f%%\n",
           count, mean_us, max_us, 100.0 * max_us / 8333.3333);
    return 0;
}
