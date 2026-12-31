function sil_report = run_c_sil_verification(seed)
%RUN_C_SIL_VERIFICATION Execute compiled C11 firmware binary against Simulink Mode 4 telemetry.
%
%   sil_report = run_c_sil_verification(42)
%
%   1. Compiles firmware_c_sil/gustbreak_sil_runner (ISO C11, -O2 -Wall -Wextra -Werror)
%   2. Runs Simulink gustbreak_windwall_sil.slx in Mode 4 (Embedded_C11_LADRC_SIL, float32)
%      across W2 (Staggered Fast-Front), W6 (168-deg Inverted + Wind-Wall + EKF),
%      and W7 (Agile Fig-8 + Vortex) on CF2X and Tello.
%   3. Pipes exact 120 Hz closed-loop inputs into the REAL compiled C11 binary.
%   4. Verifies float32 numerical parity (Simulink vs C11 RPM & LESO) and measures
%      real per-tick wall-clock execution latency (WCET) for 120 Hz embedded deployment.

    arguments
        seed (1,1) double = 42
    end

    repo_root = fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(repo_root, 'src'));
    c_dir = fullfile(repo_root, 'firmware_c_sil');
    results_dir = fullfile(repo_root, 'results');
    if ~isfolder(results_dir), mkdir(results_dir); end

    bin_path = fullfile(c_dir, 'gustbreak_sil_runner');
    if ~isfile(bin_path)
        [st, out] = system(sprintf('make -C "%s"', c_dir));
        if st ~= 0
            error('Failed to compile C11 SIL binary:\n%s', out);
        end
    end

    cases = { ...
        'cf2x',  2, 0, 'CF2X_W2_StaggeredWall'; ...
        'cf2x',  6, 1, 'CF2X_W6_Inverted_EKF'; ...
        'cf2x',  7, 1, 'CF2X_W7_AgileFig8_EKF'; ...
        'tello', 6, 1, 'Tello_W6_Inverted_EKF'};

    fprintf('\n===========================================================================\n');
    fprintf('  Running Compiled ISO C11 Firmware SIL Parity & WCET Verification\n');
    fprintf('===========================================================================\n');

    n_c = size(cases, 1);
    records = cell(n_c, 1);
    rows = cell(n_c, 10);

    for k = 1:n_c
        dm  = cases{k, 1};
        sid = cases{k, 2};
        ekf = cases{k, 3};
        tag = cases{k, 4};

        [~, m, cfg] = run_single_sim(dm, sid, 4, seed, struct('use_ekf', ekf));

        % Downsample 240 Hz plant timeline to exact 120 Hz controller ticks (1, 3, 5, ...)
        idx120 = 1:2:numel(m.t);
        t120 = m.t(idx120);

        param_file = fullfile(results_dir, ['_sil_params_' tag '.txt']);
        in_csv     = fullfile(results_dir, ['_sil_in_' tag '.csv']);
        out_csv    = fullfile(results_dir, ['_sil_out_' tag '.csv']);

        write_c11_params(param_file, cfg);
        write_c11_input_csv(in_csv, t120, m, idx120);

        cmd = sprintf('"%s" "%s" "%s" "%s"', bin_path, param_file, in_csv, out_csv);
        [st, stdout_txt] = system(cmd);
        if st ~= 0
            error('C11 SIL binary failed for %s:\n%s', tag, stdout_txt);
        end

        T_c = readtable(out_csv);
        rpm_c = [T_c.rpm1, T_c.rpm2, T_c.rpm3, T_c.rpm4];
        fhat_c = [T_c.f_hat_x, T_c.f_hat_y, T_c.f_hat_z];
        tick_us = T_c.tick_us;

        rpm_sl = m.rpm_cmd(idx120, :);
        fhat_sl = m.f_hat(idx120, :);
        N_cmp = min(size(rpm_c, 1), size(rpm_sl, 1));
        rpm_diff = abs(rpm_c(1:N_cmp, :) - rpm_sl(1:N_cmp, :));
        fhat_diff_mN = 1000.0 * abs(fhat_c(1:N_cmp, :) - fhat_sl(1:N_cmp, :));

        max_rpm_err = max(rpm_diff(:));
        rms_rpm_err = sqrt(mean(rpm_diff(:).^2));
        max_f_err_mN = max(fhat_diff_mN(:));
        mean_us = mean(tick_us);
        p99_us  = prctile_local(tick_us, 99);
        max_us  = max(tick_us);
        cpu_pct = 100.0 * p99_us / (1e6 * cfg.ts_ctrl);

        fprintf('[SIL %-22s] SimRMSE=%.2f cm (flip=%d) | MaxRPMDiff=%.4f RPM | MaxFhatDiff=%.4f mN | Tick mean=%.2f us, p99=%.2f us (%.3f%% of 120Hz)\n', ...
            tag, m.rmse_cm, m.flipped, max_rpm_err, max_f_err_mN, mean_us, p99_us, cpu_pct);

        % Clean up intermediate CSVs to keep repo spotless
        delete(param_file, in_csv, out_csv);

        rec.tag = tag;
        rec.drone = dm;
        rec.scenario_id = sid;
        rec.use_ekf = ekf;
        rec.sim_rmse_cm = m.rmse_cm;
        rec.sim_flipped = m.flipped;
        rec.max_rpm_err = max_rpm_err;
        rec.rms_rpm_err = rms_rpm_err;
        rec.max_fhat_err_mN = max_f_err_mN;
        rec.mean_tick_us = mean_us;
        rec.p99_tick_us = p99_us;
        rec.max_tick_us = max_us;
        rec.cpu_budget_pct = cpu_pct;
        rec.t = t120(1:N_cmp);
        rec.rpm_simulink = rpm_sl(1:N_cmp, :);
        rec.rpm_c11 = rpm_c(1:N_cmp, :);
        rec.fhat_simulink = fhat_sl(1:N_cmp, :);
        rec.fhat_c11 = fhat_c(1:N_cmp, :);
        rec.tick_us = tick_us(1:N_cmp);
        records{k} = rec;

        rows(k, :) = {tag, dm, sid, ekf, m.rmse_cm, max_rpm_err, max_f_err_mN, mean_us, p99_us, cpu_pct};
    end

    tbl = cell2table(rows, 'VariableNames', { ...
        'case_tag','drone','scenario_id','use_ekf','sim_rmse_cm', ...
        'max_rpm_err','max_fhat_err_mN','mean_tick_us','p99_tick_us','cpu_budget_120Hz_pct'});
    writetable(tbl, fullfile(results_dir, 'c11_sil_parity.csv'));

    sil_report.records = records;
    sil_report.table = tbl;
    save(fullfile(results_dir, 'c11_sil_report.mat'), 'sil_report', '-v7.3');
    fprintf('Saved C11 SIL parity & WCET report to %s\n', results_dir);
end

function write_c11_params(path, cfg)
    fid = fopen(path, 'w');
    d = cfg.drone; c = cfg.ctrl.c11;
    fprintf(fid, 'm %.9g\n', d.m);
    fprintf(fid, 'g %.9g\n', d.g);
    fprintf(fid, 'I %.9g %.9g %.9g\n', d.Ixx, d.Iyy, d.Izz);
    fprintf(fid, 'km %.9g\n', d.km);
    fprintf(fid, 'max_rpm_sq %.9g\n', d.max_rpm_sq);
    % Row-major flatten of 4x4 matrices
    Am = reshape(d.alloc_matrix', 1, 16);
    Ai = reshape(d.alloc_inv', 1, 16);
    fprintf(fid, 'alloc_mat'); fprintf(fid, ' %.9g', Am); fprintf(fid, '\n');
    fprintf(fid, 'alloc_inv'); fprintf(fid, ' %.9g', Ai); fprintf(fid, '\n');
    fprintf(fid, 'dt %.9g\n', cfg.ts_ctrl);
    fprintf(fid, 'kp_pos %.9g %.9g %.9g\n', c.kp_pos);
    fprintf(fid, 'ki_pos %.9g %.9g %.9g\n', c.ki_pos);
    fprintf(fid, 'kd_pos %.9g %.9g %.9g\n', c.kd_pos);
    fprintf(fid, 'int_limit %.9g %.9g %.9g\n', c.int_limit);
    fprintf(fid, 'k_att %.9g %.9g %.9g\n', c.k_att);
    fprintf(fid, 'wc_rate %.9g %.9g %.9g\n', c.wc_rate);
    fprintf(fid, 'wo_rate %.9g %.9g %.9g\n', c.wo_rate);
    fprintf(fid, 'wo_pos %.9g\n', c.wo_pos);
    fprintf(fid, 'max_tilt_rad %.9g\n', c.max_tilt_rad);
    fprintf(fid, 'max_d_acc %.9g %.9g %.9g\n', c.max_d_acc);
    fprintf(fid, 'max_d_ang %.9g %.9g %.9g\n', c.max_d_ang);
    fprintf(fid, 'flags %d %d %d\n', round(c.enable_dob), round(c.enable_antiwindup), round(c.enable_airmode));
    fprintf(fid, 'init_vel %.9g %.9g %.9g\n', cfg.init_vel);
    fprintf(fid, 'init_omega %.9g %.9g %.9g\n', cfg.init_omega);
    fprintf(fid, 'init_wrench %.9g %.9g %.9g %.9g\n', cfg.init_wrench);
    fclose(fid);
end

function write_c11_input_csv(path, t120, m, idx)
    fid = fopen(path, 'w');
    fprintf(fid, 't,prx,pry,prz,vrx,vry,vrz,arx,ary,arz,yr,px,py,pz,vx,vy,vz,qw,qx,qy,qz,wx,wy,wz\n');
    for i = 1:numel(idx)
        k = idx(i);
        fprintf(fid, '%.6f,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g\n', ...
            t120(i), ...
            m.pos_ref(k,1), m.pos_ref(k,2), m.pos_ref(k,3), ...
            m.vel_ref(k,1), m.vel_ref(k,2), m.vel_ref(k,3), ...
            m.acc_ref(k,1), m.acc_ref(k,2), m.acc_ref(k,3), ...
            m.yaw_ref(k), ...
            m.pos_fb(k,1), m.pos_fb(k,2), m.pos_fb(k,3), ...
            m.vel_fb(k,1), m.vel_fb(k,2), m.vel_fb(k,3), ...
            m.quat_fb(k,1), m.quat_fb(k,2), m.quat_fb(k,3), m.quat_fb(k,4), ...
            m.omega_fb(k,1), m.omega_fb(k,2), m.omega_fb(k,3));
    end
    fclose(fid);
end

function val = prctile_local(x, p)
    xs = sort(x(:));
    n = numel(xs);
    idx = min(n, max(1, ceil((p / 100.0) * n)));
    val = xs(idx);
end
