function m = compute_flight_metrics(sim_out, cfg)
%COMPUTE_FLIGHT_METRICS Compute quantitative stabilization, Wind-Wall & EKF KPIs.
    t          = sim_out.tout(:);
    pos        = extract_sig(sim_out, 'pos_log', 3, t);
    vel        = extract_sig(sim_out, 'vel_log', 3, t);
    quat       = extract_sig(sim_out, 'quat_log', 4, t);
    omega_body = extract_sig(sim_out, 'omega_log', 3, t);
    pos_ref    = extract_sig(sim_out, 'pos_ref_log', 3, t);
    vel_ref    = extract_sig(sim_out, 'vel_ref_log', 3, t);
    acc_ref    = extract_sig(sim_out, 'acc_ref_log', 3, t);
    yaw_ref    = extract_sig(sim_out, 'yaw_ref_log', 1, t);
    pos_fb     = extract_sig(sim_out, 'pos_fb_log', 3, t);
    vel_fb     = extract_sig(sim_out, 'vel_fb_log', 3, t);
    quat_fb    = extract_sig(sim_out, 'quat_fb_log', 4, t);
    omega_fb   = extract_sig(sim_out, 'omega_fb_log', 3, t);
    rpm_cmd    = extract_sig(sim_out, 'rpm_cmd_log', 4, t);
    rpm        = extract_sig(sim_out, 'rpm_log', 4, t);
    wind_vel   = extract_sig(sim_out, 'wind_vel_log', 3, t);
    wall_kpi   = extract_sig(sim_out, 'wall_kpi_log', 3, t); % [pitot_stag, pitot_sync, cv_pct]
    f_wind     = extract_sig(sim_out, 'f_wind_log', 3, t);
    tau_wind   = extract_sig(sim_out, 'tau_wind_log', 3, t);
    f_hat      = extract_sig(sim_out, 'f_hat_log', 3, t);
    tau_hat    = extract_sig(sim_out, 'tau_hat_log', 3, t);
    power_w    = extract_sig(sim_out, 'power_log', 1, t);
    ekf_diag   = extract_sig(sim_out, 'ekf_diag_log', 6, t); % [3sig_p_m, 3sig_att_deg, gb_x, gb_y, gb_z, nis_p]

    N = numel(t);
    pos_err_vec = pos - pos_ref;
    pos_err = vecnorm(pos_err_vec, 2, 2);

    tilt_deg = zeros(N, 1);
    ekf_att_err_deg = zeros(N, 1);
    for k = 1:N
        R = quat_to_rotm(quat(k, :)');
        tilt_deg(k) = rad2deg(acos(max(min(R(3, 3), 1.0), -1.0)));
        q1 = quat(k, :)' / max(norm(quat(k, :)), 1e-12);
        q2 = quat_fb(k, :)' / max(norm(quat_fb(k, :)), 1e-12);
        ekf_att_err_deg(k) = rad2deg(2.0 * acos(min(abs(dot(q1, q2)), 1.0)));
    end

    min_z = min(pos(:, 3));
    crashed = any(pos(:, 3) < cfg.drone.min_safe_z) || any(isnan(pos(:))) || any(pos_err > 5.0);

    if cfg.sc.is_upset
        post_mask = (t >= cfg.sc.eval_start_time);
        if any(post_mask)
            failed_recovery = any(tilt_deg(post_mask) > 45.0) || crashed;
        else
            failed_recovery = true;
        end
        flipped = failed_recovery;
        upright_time = NaN;
        for k = 1:N
            if tilt_deg(k) <= 35.0 && all(tilt_deg(k:end) <= 45.0)
                upright_time = t(k);
                break;
            end
        end
    else
        flipped = crashed || any(tilt_deg > cfg.drone.flip_angle_deg);
        upright_time = 0.0;
    end

    eval_mask = (t >= cfg.sc.eval_start_time);
    if ~any(eval_mask), eval_mask = true(N, 1); end

    rmse_m = sqrt(mean(pos_err(eval_mask).^2));
    max_drift_m = max(pos_err(eval_mask));
    max_tilt_deg = max(tilt_deg(eval_mask));

    % EKF estimation accuracy & 3-sigma covariance consistency metrics
    ekf_pos_err_vec = vecnorm(pos_fb - pos, 2, 2);
    ekf_pos_err_cm = 100.0 * sqrt(mean(ekf_pos_err_vec(eval_mask).^2));
    ekf_vel_err_mps = sqrt(mean(sum((vel_fb(eval_mask,:) - vel(eval_mask,:)).^2, 2)));
    ekf_att_rmse_deg = sqrt(mean(ekf_att_err_deg(eval_mask).^2));

    ekf_pos_3sig_cm  = 100.0 * ekf_diag(:, 1);
    ekf_att_3sig_deg = ekf_diag(:, 2);
    ekf_gbias_est    = ekf_diag(:, 3:5);
    ekf_nis_p        = ekf_diag(:, 6);
    ekf_pos_3sig_cov_pct = 100.0 * mean((100.0 * ekf_pos_err_vec(eval_mask)) <= ekf_pos_3sig_cm(eval_mask));
    ekf_att_3sig_cov_pct = 100.0 * mean(ekf_att_err_deg(eval_mask) <= ekf_att_3sig_deg(eval_mask));
    idx_120 = 1:2:N;
    ekf_outliers_rejected = sum(ekf_nis_p(idx_120) > cfg.p_ekf(7));
    if isfield(cfg, 'true_gyro_bias')
        ekf_gbias_final_err = norm(ekf_gbias_est(end, :)' - cfg.true_gyro_bias(:));
    else
        ekf_gbias_final_err = NaN;
    end

    % Settling time to <= 5 cm band
    band_m = 0.05;
    if cfg.sc.is_upset
        settle_time_s = NaN;
        for k = 1:N
            if all(pos_err(k:end) <= band_m)
                settle_time_s = t(k);
                break;
            end
        end
    else
        exceed_idx = find(pos_err > band_m);
        if isempty(exceed_idx)
            settle_time_s = 0.0;
        elseif pos_err(end) > band_m
            settle_time_s = NaN;
        else
            settle_time_s = max(0.0, t(exceed_idx(end)) - t(exceed_idx(1)));
        end
    end

    % LESO force & torque identification accuracy
    f_err = f_hat - f_wind;
    f_rmse_N = sqrt(mean(sum(f_err(eval_mask, :).^2, 2)));
    tau_err = tau_hat - tau_wind;
    tau_rmse_Nm = sqrt(mean(sum(tau_err(eval_mask, :).^2, 2)));

    fw_x = f_wind(eval_mask, 1);
    fh_x = f_hat(eval_mask, 1);
    if std(fw_x) > 1e-6 && std(fh_x) > 1e-6
        C = corrcoef(fw_x, fh_x);
        f_corr_x = C(1, 2);
    else
        f_corr_x = NaN;
    end

    % Saturation, actuator chatter & shaft energy
    sat_mask = any(rpm >= 0.98 * cfg.drone.max_rpm | rpm <= 0.02 * cfg.drone.max_rpm, 2);
    sat_ratio_pct = 100.0 * mean(sat_mask);
    dt_med = median(diff(t));
    drpm_dt = diff(rpm, 1, 1) / max(dt_med, 1e-6);
    chatter_krpm_s = sqrt(mean(drpm_dt(:).^2)) / 1000.0;
    energy_J = trapz(t, max(power_w, 0.0));

    % Wind-Wall Rise-Time Speedup (Staggered vs Synchronous Baseline)
    pitot_stag = wall_kpi(:, 1);
    pitot_sync = wall_kpi(:, 2);
    pitot_cv   = wall_kpi(:, 3);
    [rt_stag, slope_stag] = calc_front_rise(t, pitot_stag, cfg.sc.t_trigger);
    [rt_sync, slope_sync] = calc_front_rise(t, pitot_sync, cfg.sc.t_trigger);
    if ~isnan(rt_stag) && ~isnan(rt_sync) && rt_stag > 1e-3
        wall_speedup_x = rt_sync / rt_stag;
    else
        wall_speedup_x = NaN;
    end

    ctrl_names = {'Baseline_PID', 'LQI_15State', 'Geometric_LESO', 'Embedded_C11_LADRC_SIL'};
    m.scenario_id = cfg.sc.id;
    m.scenario_key = cfg.sc.key;
    m.scenario_title = cfg.sc.title;
    m.ctrl_mode = cfg.ctrl_mode;
    m.ctrl_name = ctrl_names{cfg.ctrl_mode};
    m.drone_model = cfg.drone.model_id;
    m.use_ekf = cfg.use_ekf;

    m.rmse_cm = 100.0 * rmse_m;
    m.max_drift_cm = 100.0 * max_drift_m;
    m.max_tilt_deg = max_tilt_deg;
    m.min_z_m = min_z;
    m.flipped = flipped;
    m.crashed = crashed;
    m.settle_time_s = settle_time_s;
    m.upright_time_s = upright_time;
    m.force_rmse_mN = 1000.0 * f_rmse_N;
    m.force_corr_x = f_corr_x;
    m.torque_rmse_mNm = 1000.0 * tau_rmse_Nm;
    m.sat_ratio_pct = sat_ratio_pct;
    m.chatter_krpm_s = chatter_krpm_s;
    m.energy_J = energy_J;
    m.peak_wind_mps = max(vecnorm(wind_vel, 2, 2));

    m.ekf_pos_rmse_cm = ekf_pos_err_cm;
    m.ekf_vel_rmse_mps = ekf_vel_err_mps;
    m.ekf_att_rmse_deg = ekf_att_rmse_deg;
    m.ekf_pos_3sig_cov_pct = ekf_pos_3sig_cov_pct;
    m.ekf_att_3sig_cov_pct = ekf_att_3sig_cov_pct;
    m.ekf_outliers_rejected = ekf_outliers_rejected;
    m.ekf_gbias_final_err = ekf_gbias_final_err;

    m.wall_rise_stag_s = rt_stag;
    m.wall_rise_sync_s = rt_sync;
    m.wall_speedup_x   = wall_speedup_x;
    m.wall_slope_stag  = slope_stag;
    m.wall_slope_sync  = slope_sync;
    m.wall_mean_cv_pct = mean(pitot_cv(t >= cfg.sc.t_trigger));

    % Trajectories for plotting, SIL parity & 3D HTML replay
    m.t = t;
    m.pos = pos;
    m.vel = vel;
    m.quat = quat;
    m.omega_body = omega_body;
    m.pos_ref = pos_ref;
    m.vel_ref = vel_ref;
    m.acc_ref = acc_ref;
    m.yaw_ref = yaw_ref;
    m.pos_fb = pos_fb;
    m.vel_fb = vel_fb;
    m.quat_fb = quat_fb;
    m.omega_fb = omega_fb;
    m.pos_err = pos_err;
    m.tilt_deg = tilt_deg;
    m.ekf_att_err_deg = ekf_att_err_deg;
    m.ekf_pos_3sig_cm = ekf_pos_3sig_cm;
    m.ekf_att_3sig_deg = ekf_att_3sig_deg;
    m.ekf_gbias_est = ekf_gbias_est;
    m.ekf_nis_p = ekf_nis_p;
    m.rpm_cmd = rpm_cmd;
    m.rpm = rpm;
    m.wind_vel = wind_vel;
    m.pitot_stag = pitot_stag;
    m.pitot_sync = pitot_sync;
    m.pitot_cv = pitot_cv;
    m.f_wind = f_wind;
    m.f_hat = f_hat;
    m.tau_wind = tau_wind;
    m.tau_hat = tau_hat;
    m.power_w = power_w;
end

function [rt_s, max_slope] = calc_front_rise(t, u, t_trig)
    idx_pre = find(t < t_trig & t >= max(0.0, t_trig - 0.3));
    idx_post = find(t >= t_trig & t <= t_trig + 2.5);
    rt_s = NaN; max_slope = 0.0;
    if isempty(idx_pre) || numel(idx_post) < 5
        return;
    end
    u0 = mean(u(idx_pre));
    u_seg = u(idx_post);
    t_seg = t(idx_post);
    du = diff(u_seg) ./ max(diff(t_seg), 1e-6);
    max_slope = max(du);
    u1 = max(u_seg);
    delta = u1 - u0;
    if delta < 0.8
        return;
    end
    i10 = find(u_seg >= u0 + 0.10 * delta, 1, 'first');
    i90 = find(u_seg >= u0 + 0.90 * delta, 1, 'first');
    if ~isempty(i10) && ~isempty(i90) && i90 > i10
        rt_s = t_seg(i90) - t_seg(i10);
    end
end

function arr = extract_sig(sim_out, name, ncols, t_ref)
    raw = sim_out.get(name);
    if isa(raw, 'timeseries')
        t_sig = raw.Time(:);
        d = raw.Data;
    elseif isstruct(raw) && isfield(raw, 'signals')
        t_sig = raw.time(:);
        d = raw.signals.values;
    else
        t_sig = t_ref;
        d = raw;
    end
    d = squeeze(d);
    if ncols == 1
        d = d(:);
    else
        if size(d, 2) ~= ncols && size(d, 1) == ncols
            d = d';
        end
    end
    if numel(t_sig) ~= numel(t_ref) || any(abs(t_sig - t_ref) > 1e-9)
        arr = interp1(t_sig, d, t_ref, 'previous', 'extrap');
        if ncols == 1, arr = arr(:); end
    else
        arr = d;
    end
end
