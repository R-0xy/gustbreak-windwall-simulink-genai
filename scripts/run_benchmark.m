function bench = run_benchmark(seed)
%RUN_BENCHMARK Execute full GustBreak Simulink benchmark across 4 controllers, 2 UAVs & EKF.
%
%   bench = run_benchmark(42)
%
%   Runs:
%     - Primary Platform (27 g CF2X): 7 Wind-Wall scenarios x 4 Controllers (28 runs)
%     - EKF Realistic-Sensor Stress Suite (CF2X, use_ekf=1): W2, W4, W5, W6, W7 (Geo-LESO & C11-SIL, 10 runs)
%     - Cross-Platform Generalization (87 g Tello, zero manual retuning): W2, W4, W5, W6 x 4 Controllers (16 runs)
%   Total: 54 full closed-loop Simulink runs -> CSV, Markdown, JSON & MAT results.

    arguments
        seed (1,1) double = 42
    end

    repo_root = fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(repo_root, 'src'));
    results_dir = fullfile(repo_root, 'results');
    if ~isfolder(results_dir), mkdir(results_dir); end

    fprintf('\n===========================================================================\n');
    fprintf('  GustBreak Full Simulink Benchmark (4 Controllers x 2 UAVs x EKF Suite)\n');
    fprintf('===========================================================================\n');

    all_metrics = {};
    summary_rows = {};
    idx_out = 0;

    %% 1. Primary Platform: CF2X (27 g, Ideal Truth Feedback for apples-to-apples control benchmark)
    fprintf('\n--- [1/3] Primary Platform: CF2X (27 g) x 7 Wind-Wall Scenarios x 4 Controllers ---\n');
    for sid = 1:7
        for ctrl_mode = 1:4
            [~, m] = run_single_sim('cf2x', sid, ctrl_mode, seed, struct('use_ekf', 0));
            idx_out = idx_out + 1;
            all_metrics{idx_out} = m; %#ok<AGROW>
            summary_rows(idx_out, :) = pack_row(m, 'primary_cf2x'); %#ok<AGROW>
            fprintf('  W%d | %-22s | RMSE=%6.2f cm | Peak=%6.2f cm | Flip=%d | MinZ=%5.2f m | Fcorr=%5.3f | WallSpd=%.2fx\n', ...
                sid, m.ctrl_name, m.rmse_cm, m.max_drift_cm, m.flipped, m.min_z_m, m.force_corr_x, m.wall_speedup_x);
        end
    end

    %% 2. Realistic Sensor Noise + 120 Hz EKF Suite (CF2X, use_ekf = 1)
    fprintf('\n--- [2/3] Realistic Noisy Sensors + 120 Hz EKF Suite (CF2X, use_ekf=1) ---\n');
    ekf_sids = [2, 4, 5, 6, 7];
    for sid = ekf_sids
        for ctrl_mode = [3, 4]
            [~, m] = run_single_sim('cf2x', sid, ctrl_mode, seed, struct('use_ekf', 1));
            idx_out = idx_out + 1;
            all_metrics{idx_out} = m; %#ok<AGROW>
            summary_rows(idx_out, :) = pack_row(m, 'ekf_cf2x'); %#ok<AGROW>
            fprintf('  W%d [EKF] | %-22s | RMSE=%6.2f cm | EKF_pos=%.2f cm | EKF_att=%.2f deg | Flip=%d | MinZ=%.2f m\n', ...
                sid, m.ctrl_name, m.rmse_cm, m.ekf_pos_rmse_cm, m.ekf_att_rmse_deg, m.flipped, m.min_z_m);
        end
    end

    %% 3. Cross-Platform Generalization: 87 g Tello-Class (Zero Manual Retuning)
    fprintf('\n--- [3/3] Cross-Platform Generalization: 87 g Tello-Class (Zero Manual Retuning) ---\n');
    tello_sids = [2, 4, 5, 6];
    for sid = tello_sids
        for ctrl_mode = 1:4
            [~, m] = run_single_sim('tello', sid, ctrl_mode, seed, struct('use_ekf', 0));
            idx_out = idx_out + 1;
            all_metrics{idx_out} = m; %#ok<AGROW>
            summary_rows(idx_out, :) = pack_row(m, 'tello_gen'); %#ok<AGROW>
            fprintf('  W%d [Tello] | %-22s | RMSE=%6.2f cm | Flip=%d | MinZ=%5.2f m | Energy=%.1f J\n', ...
                sid, m.ctrl_name, m.rmse_cm, m.flipped, m.min_z_m, m.energy_J);
        end
    end

    var_names = { ...
        'suite','drone_model','scenario_id','scenario_key','scenario_title', ...
        'controller','use_ekf','survived','rmse_cm','max_drift_cm','settle_time_s', ...
        'upright_time_s','max_tilt_deg','min_z_m','force_rmse_mN','force_corr_x', ...
        'torque_rmse_mNm','sat_ratio_pct','energy_J','peak_wind_mps', ...
        'ekf_pos_rmse_cm','ekf_att_rmse_deg','wall_rise_stag_s','wall_rise_sync_s', ...
        'wall_speedup_x','wall_mean_cv_pct'};

    tbl = cell2table(summary_rows, 'VariableNames', var_names);
    writetable(tbl, fullfile(results_dir, 'benchmark_summary.csv'));

    json_txt = jsonencode(table2struct(tbl), 'PrettyPrint', true);
    fid = fopen(fullfile(results_dir, 'benchmark_summary.json'), 'w');
    fprintf(fid, '%s\n', json_txt);
    fclose(fid);

    write_markdown_summary(tbl, fullfile(results_dir, 'benchmark_summary.md'));

    bench.table = tbl;
    bench.metrics = all_metrics;
    save(fullfile(results_dir, 'benchmark_results.mat'), 'bench', '-v7.3');
    fprintf('\nSaved 54-run Simulink benchmark results to %s\n', results_dir);
end

function row = pack_row(m, suite_name)
    row = { ...
        suite_name, m.drone_model, m.scenario_id, m.scenario_key, m.scenario_title, ...
        m.ctrl_name, logical(m.use_ekf > 0.5), ~m.flipped, m.rmse_cm, m.max_drift_cm, m.settle_time_s, ...
        m.upright_time_s, m.max_tilt_deg, m.min_z_m, m.force_rmse_mN, m.force_corr_x, ...
        m.torque_rmse_mNm, m.sat_ratio_pct, m.energy_J, m.peak_wind_mps, ...
        m.ekf_pos_rmse_cm, m.ekf_att_rmse_deg, m.wall_rise_stag_s, m.wall_rise_sync_s, ...
        m.wall_speedup_x, m.wall_mean_cv_pct};
end

function write_markdown_summary(tbl, md_path)
    fid = fopen(md_path, 'w');
    fprintf(fid, '# GustBreak Simulink Co-Simulation Benchmark Summary\n\n');
    fprintf(fid, '## 1. Primary Platform: Crazyflie 2.x (27 g, 120 Hz Control / 240 Hz RK4 Plant)\n\n');
    fprintf(fid, '| Scenario | Baseline PID | 15-State LQI | **Geo SE(3)+LESO** | **Embedded C11 SIL** | Wall Speedup | LESO Force Corr |\n');
    fprintf(fid, '| :--- | :---: | :---: | :---: | :---: | :---: | :---: |\n');
    for sid = 1:7
        sub = tbl(strcmp(tbl.suite, 'primary_cf2x') & tbl.scenario_id == sid, :);
        if height(sub) < 4, continue; end
        spd = sub.wall_speedup_x(3);
        spd_s = '-'; if ~isnan(spd), spd_s = sprintf('%.2fx', spd); end
        fc = sub.force_corr_x(3);
        fc_s = '-'; if ~isnan(fc), fc_s = sprintf('%.3f', fc); end
        fprintf(fid, '| %s | %s | %s | **%s** | **%s** | %s | %s |\n', ...
            sub.scenario_title{1}, fmt_cell(sub(1,:)), fmt_cell(sub(2,:)), ...
            fmt_cell(sub(3,:)), fmt_cell(sub(4,:)), spd_s, fc_s);
    end

    fprintf(fid, '\n## 2. Realistic Noisy Sensors + 120 Hz EKF Suite (CF2X, `use_ekf = 1`)\n\n');
    fprintf(fid, '| Scenario | Geo SE(3)+LESO (EKF) | Embedded C11 SIL (EKF) | EKF Pos RMSE | EKF Att RMSE |\n');
    fprintf(fid, '| :--- | :---: | :---: | :---: | :---: |\n');
    for sid = [2, 4, 5, 6, 7]
        sub = tbl(strcmp(tbl.suite, 'ekf_cf2x') & tbl.scenario_id == sid, :);
        if height(sub) < 2, continue; end
        fprintf(fid, '| %s | **%s** | **%s** | %.2f cm | %.2f deg |\n', ...
            sub.scenario_title{1}, fmt_cell(sub(1,:)), fmt_cell(sub(2,:)), ...
            sub.ekf_pos_rmse_cm(1), sub.ekf_att_rmse_deg(1));
    end

    fprintf(fid, '\n## 3. Cross-Platform Generalization: 87 g Tello-Class (Zero Manual Retuning)\n\n');
    fprintf(fid, '| Scenario | Baseline PID | 15-State LQI | **Geo SE(3)+LESO** | **Embedded C11 SIL** |\n');
    fprintf(fid, '| :--- | :---: | :---: | :---: | :---: |\n');
    for sid = [2, 4, 5, 6]
        sub = tbl(strcmp(tbl.suite, 'tello_gen') & tbl.scenario_id == sid, :);
        if height(sub) < 4, continue; end
        fprintf(fid, '| %s | %s | %s | **%s** | **%s** |\n', ...
            sub.scenario_title{1}, fmt_cell(sub(1,:)), fmt_cell(sub(2,:)), ...
            fmt_cell(sub(3,:)), fmt_cell(sub(4,:)));
    end
    fclose(fid);
end

function s = fmt_cell(r)
    if ~r.survived
        s = sprintf('Crash/Flip (%.1f cm)', r.rmse_cm);
    else
        s = sprintf('%.2f cm', r.rmse_cm);
    end
end
