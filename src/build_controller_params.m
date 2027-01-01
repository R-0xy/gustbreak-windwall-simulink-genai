function ctrl = build_controller_params(drone, overrides)
%BUILD_CONTROLLER_PARAMS Synthesize 4 controllers: PID, 15-State LQI, Geo-LESO, C11 LADRC SIL.
%
%   All gains are mass- and inertia-normalized for zero-retuning cross-platform
%   portability (27 g Crazyflie 2.x -> 87 g Tello-class micro-UAV).

    arguments
        drone (1,1) struct
        overrides struct = struct()
    end

    %% 1. Baseline Cascaded Euler PID (calm-air hover, no DOB)
    ctrl.pid.kp_pos = [6.0; 6.0; 10.0];
    ctrl.pid.ki_pos = [0.8; 0.8; 1.2];
    ctrl.pid.kd_pos = [4.2; 4.2; 5.5];
    ctrl.pid.int_limit = [0.35; 0.35; 0.25];
    ctrl.pid.kr_att = [180.0; 180.0; 80.0] .* [drone.Ixx; drone.Iyy; drone.Izz];
    ctrl.pid.kw_att = [24.0; 24.0; 16.0] .* [drone.Ixx; drone.Iyy; drone.Izz];
    ctrl.pid.max_tilt_rad = deg2rad(32.0);

    %% 2. Full-State 15-State LQI (Zero-Toolbox Real Ordered Schur CARE)
    A_lin = zeros(15, 15);
    A_lin(1:6, 7:12) = eye(6);
    A_lin(7, 5) = drone.g;
    A_lin(8, 4) = -drone.g;
    A_lin(13:15, 1:3) = eye(3);

    B_lin = zeros(15, 4);
    B_lin(9, 1)  = 1.0 / drone.m;
    B_lin(10, 2) = 1.0 / drone.Ixx;
    B_lin(11, 3) = 1.0 / drone.Iyy;
    B_lin(12, 4) = 1.0 / drone.Izz;

    q_diag = [120, 120, 160, 8, 8, 16, 18, 18, 24, 0.35, 0.35, 0.60, 140, 140, 160];
    f_ref  = max(drone.m * 8.0, 1e-4);
    tx_ref = max(drone.Ixx * 32.0, 1e-6);
    ty_ref = max(drone.Iyy * 32.0, 1e-6);
    tz_ref = max(drone.Izz * 18.0, 1e-6);
    r_diag = [1/f_ref^2, 1/tx_ref^2, 1/ty_ref^2, 1/tz_ref^2];

    [P_lqi, K_lqi, care_res] = solve_care_schur(A_lin, B_lin, diag(q_diag), diag(r_diag));
    ctrl.lqi.K = K_lqi;
    ctrl.lqi.P = P_lqi;
    ctrl.lqi.care_residual = care_res;
    ctrl.lqi.int_limit = [0.60; 0.60; 0.35];

    %% 3. Proposed Geometric SE(3) + Dual-Channel Anti-Windup LESO (Double-Precision Reference)
    ctrl.geo.kp_pos = [15.5; 15.5; 20.0];
    ctrl.geo.ki_pos = [2.8; 2.8; 3.2];
    ctrl.geo.kd_pos = [8.2; 8.2; 9.0];
    ctrl.geo.int_limit = [0.60; 0.60; 0.40];

    ctrl.geo.kr_att = [290.0; 290.0; 120.0] .* [drone.Ixx; drone.Iyy; drone.Izz];
    ctrl.geo.kw_att = [36.0; 36.0; 24.0] .* [drone.Ixx; drone.Iyy; drone.Izz];

    % Motor-lag-aware observer bandwidths [rad/s]
    ctrl.geo.obs_bw_pos = min(18.0, 0.28 / drone.motor_tau);
    ctrl.geo.obs_bw_att = min(23.0, 0.34 / drone.motor_tau);
    ctrl.geo.enable_dob = 1.0;
    ctrl.geo.enable_antiwindup = 1.0;
    ctrl.geo.enable_airmode = 1.0;

    ctrl.geo.max_tilt_rad = deg2rad(44.0);
    ctrl.geo.max_dist_acc = [16.0; 16.0; 12.0];
    ctrl.geo.max_dist_ang_acc = [140.0; 140.0; 70.0];

    %% 4. Embedded C11 LADRC SIL Controller (Float32 Exact Discrete Pole-Placement Mirror)
    % Inner rate bandwidth wc_rate = [36, 36, 24], outer attitude P k_att = kr/wc = [8.056, 8.056, 5.0]
    ctrl.c11.kp_pos = ctrl.geo.kp_pos;
    ctrl.c11.ki_pos = ctrl.geo.ki_pos;
    ctrl.c11.kd_pos = ctrl.geo.kd_pos;
    ctrl.c11.int_limit = ctrl.geo.int_limit;
    ctrl.c11.wc_rate = [36.0; 36.0; 24.0];
    ctrl.c11.k_att   = [290.0/36.0; 290.0/36.0; 120.0/24.0];
    ctrl.c11.wo_pos  = ctrl.geo.obs_bw_pos;
    ctrl.c11.wo_rate = [ctrl.geo.obs_bw_att; ctrl.geo.obs_bw_att; min(18.0, 0.28 / drone.motor_tau)];
    ctrl.c11.max_tilt_rad = ctrl.geo.max_tilt_rad;
    ctrl.c11.max_d_acc = ctrl.geo.max_dist_acc;
    ctrl.c11.max_d_ang = ctrl.geo.max_dist_ang_acc;
    ctrl.c11.enable_dob = 1.0;
    ctrl.c11.enable_antiwindup = 1.0;
    ctrl.c11.enable_airmode = 1.0;
    ctrl.c11.enable_tilt_priority = 1.0;

    %% Apply optional GenAI Blue-Team / ablation overrides
    if isfield(overrides, 'kp_pos'), ctrl.geo.kp_pos = overrides.kp_pos(:); ctrl.c11.kp_pos = overrides.kp_pos(:); end
    if isfield(overrides, 'ki_pos'), ctrl.geo.ki_pos = overrides.ki_pos(:); ctrl.c11.ki_pos = overrides.ki_pos(:); end
    if isfield(overrides, 'kd_pos'), ctrl.geo.kd_pos = overrides.kd_pos(:); ctrl.c11.kd_pos = overrides.kd_pos(:); end
    if isfield(overrides, 'obs_bw_pos')
        ctrl.geo.obs_bw_pos = overrides.obs_bw_pos;
        ctrl.c11.wo_pos = overrides.obs_bw_pos;
    end
    if isfield(overrides, 'obs_bw_att')
        ctrl.geo.obs_bw_att = overrides.obs_bw_att;
        ctrl.c11.wo_rate = [overrides.obs_bw_att; overrides.obs_bw_att; min(overrides.obs_bw_att, 18.0)];
    end
    if isfield(overrides, 'motor_lag_aware') && overrides.motor_lag_aware
        ctrl.geo.obs_bw_pos = min(ctrl.geo.obs_bw_pos, 0.28 / drone.motor_tau);
        ctrl.geo.obs_bw_att = min(ctrl.geo.obs_bw_att, 0.34 / drone.motor_tau);
        ctrl.c11.wo_pos = ctrl.geo.obs_bw_pos;
        ctrl.c11.wo_rate = [ctrl.geo.obs_bw_att; ctrl.geo.obs_bw_att; min(ctrl.geo.obs_bw_att, 0.28 / drone.motor_tau)];
    end
    if isfield(overrides, 'enable_dob')
        ctrl.geo.enable_dob = double(overrides.enable_dob);
        ctrl.c11.enable_dob = double(overrides.enable_dob);
    end
    if isfield(overrides, 'enable_antiwindup')
        ctrl.geo.enable_antiwindup = double(overrides.enable_antiwindup);
        ctrl.c11.enable_antiwindup = double(overrides.enable_antiwindup);
    end
    if isfield(overrides, 'enable_airmode')
        ctrl.geo.enable_airmode = double(overrides.enable_airmode);
        ctrl.c11.enable_airmode = double(overrides.enable_airmode);
    end
    if isfield(overrides, 'enable_tilt_priority')
        ctrl.geo.enable_tilt_priority = double(overrides.enable_tilt_priority);
        ctrl.c11.enable_tilt_priority = double(overrides.enable_tilt_priority);
    else
        ctrl.geo.enable_tilt_priority = 1.0;
        ctrl.c11.enable_tilt_priority = 1.0;
    end
end
