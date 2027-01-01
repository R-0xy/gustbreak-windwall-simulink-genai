function [cfg, dryden_noise_in, sensor_noise_in] = create_sim_config(drone_name, scenario_id, ctrl_mode, seed, overrides, red_attack)
%CREATE_SIM_CONFIG Build unified workspace struct for models/gustbreak_windwall_sil.slx.
%
%   [cfg, dryden_noise_in, sensor_noise_in] = create_sim_config(drone_name, scenario_id, ctrl_mode, seed, overrides, red_attack)
%
%   ctrl_mode:
%     1 = Baseline_Cascaded_PID
%     2 = FullState_LQI_15State
%     3 = Geometric_SE3_Dual_LESO
%     4 = Embedded_C11_LADRC_SIL  (float32 discrete pole-placement firmware mirror)
%
%   Optional overrides fields:
%     use_ekf (0|1), mass_scale, inertia_scale, motor_tau_scale,
%     uwb_outlier_amp, init_roll_deg, init_pitch_deg, plus Blue-Team gains/flags.

    arguments
        drone_name (1,:) char = 'cf2x'
        scenario_id = 2
        ctrl_mode (1,1) double {mustBeMember(ctrl_mode, [1, 2, 3, 4])} = 3
        seed (1,1) double = 42
        overrides struct = struct()
        red_attack struct = struct()
    end

    drone = get_drone_params(drone_name);
    wall  = get_windwall_params(seed);
    sc    = get_scenario_config(scenario_id, seed, red_attack);
    ctrl  = build_controller_params(drone, overrides);

    cfg.drone = drone;
    cfg.wall  = wall;
    cfg.sc    = sc;
    cfg.ctrl  = ctrl;

    cfg.ts_sim    = sc.ts_sim;
    cfg.ts_ctrl   = sc.ts_ctrl;
    cfg.ts_wall   = sc.ts_wall;
    cfg.stop_time = sc.duration;
    cfg.ctrl_mode = ctrl_mode;

    % Switchable realistic noisy IMU/UWB/Optical-Flow + 12-state ES-EKF feedback (0 = Ideal, 1 = Noisy + ES-EKF)
    if isfield(overrides, 'use_ekf')
        cfg.use_ekf = double(overrides.use_ekf);
    else
        cfg.use_ekf = 0.0;
    end

    % Reference & Initial Conditions (with optional Monte Carlo upset attitude overrides)
    cfg.ref_mode   = sc.ref_mode;
    cfg.target_pos = sc.target_pos(:);
    cfg.target_yaw = sc.target_yaw;
    cfg.init_pos   = sc.init_pos(:);
    cfg.init_vel   = sc.init_vel(:);
    cfg.init_quat  = sc.init_quat(:);
    cfg.init_omega = sc.init_omega(:);

    if isfield(overrides, 'init_roll_deg') || isfield(overrides, 'init_pitch_deg')
        r_d = rad2deg(sc.init_rpy(1));
        p_d = rad2deg(sc.init_rpy(2));
        y_d = rad2deg(sc.init_rpy(3));
        if isfield(overrides, 'init_roll_deg'),  r_d = overrides.init_roll_deg;  end
        if isfield(overrides, 'init_pitch_deg'), p_d = overrides.init_pitch_deg; end
        cfg.init_quat = euler_xyz_to_quat([deg2rad(r_d); deg2rad(p_d); deg2rad(y_d)]);
    end

    if sc.is_upset
        cfg.init_rpm    = repmat(0.35 * drone.hover_rpm, 4, 1);
        cfg.init_wrench = [0.12 * drone.weight; 0.0; 0.0; 0.0];
    else
        cfg.init_rpm    = repmat(drone.hover_rpm, 4, 1);
        cfg.init_wrench = [drone.weight; 0.0; 0.0; 0.0];
    end

    % Matrices
    cfg.alloc_matrix = drone.alloc_matrix;
    cfg.alloc_inv    = drone.alloc_inv;
    cfg.lqi_K        = ctrl.lqi.K;

    % Integral clamp vectors
    cfg.pid_int_limit = ctrl.pid.int_limit(:);
    cfg.lqi_int_limit = ctrl.lqi.int_limit(:);
    cfg.geo_int_limit = ctrl.geo.int_limit(:);

    % Packed NOMINAL drone parameter vector [22 x 1] (known to controllers)
    cfg.p_drone = [ ...
        drone.m; drone.g; drone.rho; ...
        drone.Ixx; drone.Iyy; drone.Izz; ...
        drone.arm; drone.kf; drone.km; ...
        drone.max_thrust; drone.max_rpm; drone.max_rpm_sq; ...
        drone.prop_radius; drone.motor_tau; ...
        drone.drag_coeff(:); ...
        drone.body_drag_area(:); ...
        drone.cp_offset_body(3); ...
        drone.gust_torque_scale];

    % Packed TRUE PLANT parameter vector [22 x 1] (supports unmodeled mass/inertia/motor-lag uncertainty)
    m_sc   = 1.0; if isfield(overrides, 'mass_scale'),      m_sc   = overrides.mass_scale;      end
    i_sc   = 1.0; if isfield(overrides, 'inertia_scale'),   i_sc   = overrides.inertia_scale;   end
    tau_sc = 1.0; if isfield(overrides, 'motor_tau_scale'), tau_sc = overrides.motor_tau_scale; end

    cfg.p_drone_plant = cfg.p_drone;
    cfg.p_drone_plant(1)   = drone.m * m_sc;
    cfg.p_drone_plant(4:6) = [drone.Ixx; drone.Iyy; drone.Izz] * i_sc;
    cfg.p_drone_plant(14)  = drone.motor_tau * tau_sc;
    cfg.plant_motor_tau    = drone.motor_tau * tau_sc;

    % Packed Baseline PID parameter vector [16 x 1]
    cfg.p_pid = [ ...
        ctrl.pid.kp_pos(:); ctrl.pid.ki_pos(:); ctrl.pid.kd_pos(:); ...
        ctrl.pid.kr_att(:); ctrl.pid.kw_att(:); ctrl.pid.max_tilt_rad];

    % Packed Geometric SE(3) + Dual-LESO parameter vector [29 x 1]
    cfg.p_geo = [ ...
        ctrl.geo.kp_pos(:); ctrl.geo.ki_pos(:); ctrl.geo.kd_pos(:); ...
        ctrl.geo.kr_att(:); ctrl.geo.kw_att(:); ctrl.geo.max_tilt_rad; ...
        ctrl.geo.obs_bw_pos; ctrl.geo.obs_bw_att; ...
        ctrl.geo.enable_dob; ctrl.geo.enable_antiwindup; ...
        ctrl.geo.max_dist_acc(:); ctrl.geo.max_dist_ang_acc(:); ...
        cfg.ts_ctrl; ctrl.geo.enable_airmode; ctrl.geo.enable_tilt_priority];

    % Packed Embedded C11 LADRC SIL parameter vector [34 x 1]
    cfg.p_c11 = [ ...
        ctrl.c11.kp_pos(:); ctrl.c11.ki_pos(:); ctrl.c11.kd_pos(:); ...
        ctrl.c11.int_limit(:); ctrl.c11.k_att(:); ctrl.c11.wc_rate(:); ...
        ctrl.c11.wo_rate(:); ctrl.c11.wo_pos; ctrl.c11.max_tilt_rad; ...
        ctrl.c11.max_d_acc(:); ctrl.c11.max_d_ang(:); ...
        ctrl.c11.enable_dob; ctrl.c11.enable_antiwindup; ctrl.c11.enable_airmode; ...
        ctrl.c11.enable_tilt_priority; cfg.ts_ctrl];

    % Packed Programmable Wind-Wall Digital Twin parameter vector [20 x 1]
    u_base_init = wall.u_max * (sc.base_duty ^ 0.88) * (1.0 - 0.06 * (1.0 - sc.base_duty));
    cfg.wall_init_vel = repmat(u_base_init, wall.n_fans, 1);
    cfg.wall_tau_factors = wall.tau_factors(:); % [64 x 1]
    cfg.wall_gauss_k5 = wall.gauss_k5(:);       % [5 x 1]
    cfg.p_wall = [ ...
        sc.wall_mode; ...          % 1
        sc.supercell_id; ...       % 2
        sc.base_duty; ...          % 3
        sc.peak_duty; ...          % 4
        sc.overdrive_gain; ...     % 5
        sc.stagger_dt; ...         % 6
        sc.t_trigger; ...          % 7
        sc.pulse_width; ...        % 8
        sc.shear_gain; ...         % 9
        sc.vortex_gain; ...        % 10
        sc.lateral_gain; ...       % 11
        sc.updraft_gain; ...       % 12
        sc.mod_freq_hz; ...        % 13
        sc.burst_amp; ...          % 14
        wall.u_max; ...            % 15
        wall.tau_up; ...           % 16
        wall.tau_down; ...         % 17
        cfg.ts_wall; ...           % 18
        sc.dryden_spatial_shear; ... % 19
        wall.x_wall];              % 20

    % Native Simulink Dryden MIL-F-8785C Filter Coefficients & Seeded White Noise
    if sc.dryden_enable > 0.5
        dry = compute_dryden_tustin_coeffs( ...
            sc.dryden_sigma, sc.dryden_altitude, sc.dryden_airspeed, ...
            sc.ts_sim, sc.duration + 0.5, sc.seed);
    else
        dry = compute_dryden_tustin_coeffs( ...
            [0; 0; 0], 2.0, 2.5, sc.ts_sim, sc.duration + 0.5, sc.seed);
    end
    cfg.dryden_num_x = dry.num(1, :); cfg.dryden_den_x = dry.den(1, :);
    cfg.dryden_num_y = dry.num(2, :); cfg.dryden_den_y = dry.den(2, :);
    cfg.dryden_num_z = dry.num(3, :); cfg.dryden_den_z = dry.den(3, :);
    dryden_noise_in  = dry.noise_matrix;

    % Deterministic Realistic Sensor Noise Matrix (12 noise channels + time = 13 cols @ 120 Hz):
    %   cols 1..3   : UWB/Optical-Flow/Baro position noise [m] (sigma = 0.012 m)
    %   cols 4..6   : Velocity measurement noise [m/s]        (sigma = 0.030 m/s)
    %   cols 7..9   : MEMS IMU gyro noise [rad/s] + bias      (sigma = 0.020 rad/s + bias)
    %   cols 10..12 : 3-axis AHRS rotation-vector jitter [rad](sigma = 0.012 rad ~ 0.69 deg)
    n_c = ceil((sc.duration + 0.5) / cfg.ts_ctrl) + 5;
    t_c = (0:n_c-1)' * cfg.ts_ctrl;
    rng(sc.seed + 505, 'twister');
    n_pos  = 0.012 * randn(n_c, 3);
    n_vel  = 0.030 * randn(n_c, 3);
    g_bias = [0.014, -0.011, 0.008]; % Constant MEMS gyro bias [rad/s]
    n_gyro = 0.020 * randn(n_c, 3) + repmat(g_bias, n_c, 1);
    n_att  = 0.012 * randn(n_c, 3);  % 3-axis small rotation vector noise [rad]

    % Optional UWB multipath NLOS outlier burst injection (3x 100 ms bursts) for Mahalanobis chi^2 gate validation
    if isfield(overrides, 'uwb_outlier_amp') && overrides.uwb_outlier_amp > 0
        amp = overrides.uwb_outlier_amp;
        spike_times = [1.4, 2.8, 4.2];
        burst_ticks = 12; % 12 ticks @ 120 Hz = 100 ms realistic NLOS multipath reflection
        for s_idx = 1:numel(spike_times)
            k_sp = round(spike_times(s_idx) / cfg.ts_ctrl) + 1;
            dir_v = [1.0, -0.7, 0.5]; dir_v = dir_v / norm(dir_v);
            if mod(s_idx, 2) == 0, dir_v = -dir_v; end
            for b_i = 0:(burst_ticks - 1)
                if (k_sp + b_i) <= n_c
                    n_pos(k_sp + b_i, :) = n_pos(k_sp + b_i, :) + amp * dir_v;
                end
            end
        end
    end

    sensor_noise_in = [t_c, n_pos, n_vel, n_gyro, n_att];
    cfg.true_gyro_bias = g_bias(:);

    % 12-State Error-State EKF Parameters [8 x 1]:
    %   [sigma_pos, sigma_vel, sigma_gyro, sigma_att, sigma_acc_proc, sigma_bg_rw, chi2_gate_pos, dt]
    chi2_gate = 16.266;
    if isfield(overrides, 'chi2_gate_pos')
        chi2_gate = overrides.chi2_gate_pos;
    end
    cfg.p_ekf = [0.012; 0.030; 0.090; 0.012; 14.0; 0.005; chi2_gate; cfg.ts_ctrl];
    cfg.ekf_P_pv_init  = reshape(diag([0.02^2, 0.02^2, 0.02^2, 0.05^2, 0.05^2, 0.05^2]), 36, 1);
    cfg.ekf_P_att_init = reshape(diag([0.02^2, 0.02^2, 0.02^2, 0.02^2, 0.02^2, 0.02^2]), 36, 1);
end
