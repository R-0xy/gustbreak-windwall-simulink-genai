function export_replay_json()
%EXPORT_REPLAY_JSON Export compact 30 Hz telemetry JSON for the offline 3D HTML Replay Cockpit.
    repo_root = fileparts(fileparts(mfilename('fullpath')));
    results_dir = fullfile(repo_root, 'results');
    S_b = load(fullfile(results_dir, 'benchmark_results.mat'));
    S_r = load(fullfile(results_dir, 'redblue_campaign.mat'));
    S_s = load(fullfile(results_dir, 'c11_sil_report.mat'));

    bench = S_b.bench;
    campaign = S_r.campaign;
    sil_rep = S_s.sil_report;

    % Select 4 high-impact scenarios for interactive 3D replay (30 Hz = stride 8 from 240 Hz)
    scenarios = struct();

    % 1. W2 Staggered Fast-Front: Baseline PID vs Geo-LESO
    w2_pid = find_m(bench.metrics, 'cf2x', 2, 'Baseline_PID', 0);
    w2_geo = find_m(bench.metrics, 'cf2x', 2, 'Geometric_LESO', 0);
    scenarios.w2_fast_front = pack_pair('W2: 2x2 Staggered Fast-Front Wind-Wall (CF2X)', ...
        'Baseline PID', w2_pid, 'Geometric SE(3)+LESO', w2_geo, 8);

    % 2. W6 168-deg Inverted Drop in Wind-Wall (EKF ON): LQI Crash vs Geo-LESO+EKF
    w6_lqi = find_m(bench.metrics, 'cf2x', 6, 'LQI_15State', 0);
    w6_ekf = find_m(bench.metrics, 'cf2x', 6, 'Geometric_LESO', 1);
    scenarios.w6_inverted_ekf = pack_pair('W6: 168° Gimbal-Lock Drop in Wind-Wall (EKF ON)', ...
        '15-State LQI (Crash)', w6_lqi, 'Geo-LESO + Noisy EKF', w6_ekf, 6);

    % 3. Red/Blue Round 3 (87g Tello 168-deg Drop): Before Patch B3 vs After Patch B3
    r3 = campaign.rounds{3};
    scenarios.r3_redblue_tello = pack_raw_pair('Red/Blue R3: 87 g Tello 168° Drop (EKF ON)', ...
        'Before Blue Patch B3 (Crash)', r3.traj_tl_before, r3.tl_before, ...
        'After Blue Patch B3 (Recovered)', r3.traj_tl_after, r3.tl_after, 6);

    % 4. W7 Agile 3D Figure-8 Across Staggered Vortex Corridor (EKF ON)
    w7_pid = find_m(bench.metrics, 'cf2x', 7, 'Baseline_PID', 0);
    w7_geo = find_m(bench.metrics, 'cf2x', 7, 'Geometric_LESO', 1);
    scenarios.w7_agile_fig8 = pack_pair('W7: Agile 3D Figure-8 in Vortex Corridor (EKF ON)', ...
        'Baseline PID', w7_pid, 'Geo-LESO + Noisy EKF', w7_geo, 8);

    payload.scenarios = scenarios;
    payload.sil_summary = table2struct(sil_rep.table);
    payload.redblue_summary = table2struct(campaign.table);
    mc_mat = fullfile(results_dir, 'monte_carlo_results.mat');
    if isfile(mc_mat)
        S_mc = load(mc_mat);
        payload.monte_carlo_summary = S_mc.mc.stats;
    end

    out_json = fullfile(results_dir, 'replay_data.json');
    fid = fopen(out_json, 'w');
    fprintf(fid, '%s\n', jsonencode(payload));
    fclose(fid);
    fprintf('Exported 30 Hz interactive replay dataset: %s\n', out_json);
end

function p = pack_pair(title_str, label_a, ma, label_b, mb, stride)
    ia = 1:stride:numel(ma.t);
    ib = 1:stride:numel(mb.t);
    N = min(numel(ia), numel(ib));
    ia = ia(1:N); ib = ib(1:N);
    p.title = title_str;
    p.label_a = label_a;
    p.label_b = label_b;
    p.t = round(ma.t(ia), 3);
    p.pos_ref = round(mb.pos_ref(ib, :), 4);
    p.pos_a = round(ma.pos(ia, :), 4);
    p.quat_a = round(ma.quat(ia, :), 4);
    p.pos_b = round(mb.pos(ib, :), 4);
    p.quat_b = round(mb.quat(ib, :), 4);
    p.pitot_stag = round(mb.pitot_stag(ib), 3);
    p.pitot_sync = round(mb.pitot_sync(ib), 3);
    p.f_wind_x = round(1000 * mb.f_wind(ib, 1), 2);
    p.f_hat_x  = round(1000 * mb.f_hat(ib, 1), 2);
    p.rmse_a = round(ma.rmse_cm, 2);
    p.rmse_b = round(mb.rmse_cm, 2);
    p.survived_a = ~ma.flipped;
    p.survived_b = ~mb.flipped;
    p.speedup_x = round(mb.wall_speedup_x, 2);
end

function p = pack_raw_pair(title_str, label_a, ta, sa, label_b, tb, sb, stride)
    ia = 1:stride:numel(ta.t);
    ib = 1:stride:numel(tb.t);
    N = min(numel(ia), numel(ib));
    ia = ia(1:N); ib = ib(1:N);
    p.title = title_str;
    p.label_a = label_a;
    p.label_b = label_b;
    p.t = round(ta.t(ia), 3);
    p.pos_ref = round(tb.pos_ref(ib, :), 4);
    p.pos_a = round(ta.pos(ia, :), 4);
    p.quat_a = round(ta.quat(ia, :), 4);
    p.pos_b = round(tb.pos(ib, :), 4);
    p.quat_b = round(tb.quat(ib, :), 4);
    p.pitot_stag = round(tb.pitot_stag(ib), 3);
    p.pitot_sync = round(tb.pitot_sync(ib), 3);
    p.f_wind_x = round(1000 * tb.f_wind(ib, 1), 2);
    p.f_hat_x  = round(1000 * tb.f_hat(ib, 1), 2);
    p.rmse_a = round(sa.rmse_cm, 2);
    p.rmse_b = round(sb.rmse_cm, 2);
    p.survived_a = ~sa.flipped;
    p.survived_b = ~sb.flipped;
    p.speedup_x = round(sb.wall_speedup_x, 2);
end

function mm = find_m(metrics_cell, drone, sid, ctrl_name, use_ekf)
    for k = 1:numel(metrics_cell)
        m = metrics_cell{k};
        if strcmp(m.drone_model, drone) && m.scenario_id == sid && strcmp(m.ctrl_name, ctrl_name) && round(m.use_ekf) == round(use_ekf)
            mm = m; return;
        end
    end
    error('Metric not found: %s W%d %s ekf=%d', drone, sid, ctrl_name, use_ekf);
end
