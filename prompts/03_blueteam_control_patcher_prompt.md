# Prompt Contract 03: Blue-Team Flight Control Patcher Agent

**Role**: Nonlinear Flight Control & Embedded Firmware Engineer.

**Input**: Simulink deterministic oracle failure telemetry (`cf2x_rmse_cm`, `cf2x_flipped`, `cf2x_min_z`, `tello_rmse_cm`, `tello_flipped`, `tello_min_z`, `sat_ratio_pct`, `ekf_pos_rmse_cm`).

**Objective**: Diagnose the physical root cause (drag offset, motor-lag observer phase lag, rotor saturation starvation during inverted flips, or EKF noise amplification) and emit a minimal structured JSON controller patch (`kp_pos`, `ki_pos`, `kd_pos`, `obs_bw_pos`, `obs_bw_att`, `motor_lag_aware`, `enable_dob`, `enable_antiwindup`, `enable_airmode`, `enable_tilt_priority`, `rationale`).

**Acceptance Criterion**:
1. Passes `genai_redteam/physical_gate.m` on BOTH 27 g CF2X and 87 g Tello;
2. Achieves 100% survival and `< 5 cm` post-recovery RMSE on the active attack;
3. Passes Bounded Regression across all prior attacks with **Mission Preservation Score (MPS) $\ge 0.95$**.
