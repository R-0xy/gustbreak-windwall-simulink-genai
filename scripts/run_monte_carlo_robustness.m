function mc = run_monte_carlo_robustness(seed)
%RUN_MONTE_CARLO_ROBUSTNESS 30-trial Simulink Monte Carlo Plant-Uncertainty & Outlier Stress Suite.
%
%   mc = run_monte_carlo_robustness(42)
%
%   Evaluates zero-retuning Geometric SE(3)+Dual-LESO under realistic 12-state ES-EKF
%   across 30 randomized closed-loop Simulink trials (15 CF2X 27 g + 15 Tello 87 g):
%     - Unmodeled plant mass uncertainty:        +/- 15%
%     - Unmodeled plant inertia uncertainty:     +/- 15%
%     - Unmodeled motor lag (tau_m) uncertainty: +/- 20%
%     - Randomized W6 inverted release angles:   roll in [150, 178] deg, pitch in [65, 84] deg
%     - Independent Dryden turbulence & sensor noise seeds + 35 cm UWB multipath spikes
%   Also runs a direct A/B ablation of the ES-EKF Mahalanobis chi^2 UWB outlier gate.

    arguments
        seed (1,1) double = 42
    end

    repo_root = fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(repo_root, 'src'));
    results_dir = fullfile(repo_root, 'results');
    if ~isfolder(results_dir), mkdir(results_dir); end

    fprintf('\n===========================================================================\n');
    fprintf('  GustBreak 30-Trial Monte Carlo Plant-Uncertainty & ES-EKF Stress Suite\n');
    fprintf('===========================================================================\n');

    rng(seed + 777, 'twister');
    drones = {'cf2x', 'tello'};
    n_per_drone = 15; % 8 W6 inverted + 7 W5 composite Dryden/Wind-Wall
    n_total = numel(drones) * n_per_drone;

    rows = cell(n_total, 15);
    trial_idx = 0;

    for di = 1:numel(drones)
        dm = drones{di};
        for k = 1:n_per_drone
            trial_idx = trial_idx + 1;
            is_w6 = (k <= 8);
            sid = 5; if is_w6, sid = 6; end

            m_sc   = 0.85 + 0.30 * rand(); % [0.85, 1.15] (+/-15% mass)
            i_sc   = 0.85 + 0.30 * rand(); % [0.85, 1.15] (+/-15% inertia)
            tau_sc = 0.80 + 0.40 * rand(); % [0.80, 1.20] (+/-20% motor lag)
            t_seed = seed + 100 * trial_idx;

            ov = struct( ...
                'use_ekf', 1, ...
                'mass_scale', m_sc, ...
                'inertia_scale', i_sc, ...
                'motor_tau_scale', tau_sc, ...
                'uwb_outlier_amp', 0.50);

            roll_d = 0.0; pitch_d = 0.0;
            if is_w6
                roll_d  = 150.0 + 28.0 * rand(); % [150, 178] deg
                pitch_d = 65.0  + 19.0 * rand(); % [65, 84] deg
                ov.init_roll_deg  = roll_d;
                ov.init_pitch_deg = pitch_d;
            end

            [~, m] = run_single_sim(dm, sid, 3, t_seed, ov);

            rows(trial_idx, :) = { ...
                trial_idx, dm, sid, t_seed, m_sc, i_sc, tau_sc, roll_d, pitch_d, ...
                double(~m.flipped), m.rmse_cm, m.min_z_m, ...
                m.ekf_pos_rmse_cm, m.ekf_pos_3sig_cov_pct, m.ekf_outliers_rejected};

            fprintf('  MC %02d/%02d | %-5s W%d | m=%.2fx I=%.2fx tau=%.2fx | Surv=%d | RMSE=%5.2f cm | MinZ=%4.2f m | 3sig=%5.1f%% | Rej=%d\n', ...
                trial_idx, n_total, dm, sid, m_sc, i_sc, tau_sc, ~m.flipped, m.rmse_cm, m.min_z_m, ...
                m.ekf_pos_3sig_cov_pct, m.ekf_outliers_rejected);
        end
    end

    tbl = cell2table(rows, 'VariableNames', { ...
        'trial','drone_model','scenario_id','seed','mass_scale','inertia_scale','motor_tau_scale', ...
        'init_roll_deg','init_pitch_deg','survived','rmse_cm','min_z_m', ...
        'ekf_pos_rmse_cm','ekf_pos_3sig_cov_pct','ekf_outliers_rejected'});
    writetable(tbl, fullfile(results_dir, 'monte_carlo_robustness.csv'));

    % Direct A/B Ablation: ES-EKF Mahalanobis chi^2 Gate ON (16.266) vs OFF (1e9) under 3x 100 ms 50 cm UWB NLOS bursts
    [~, m_gate_on]  = run_single_sim('cf2x', 2, 3, seed, struct('use_ekf', 1, 'uwb_outlier_amp', 0.50, 'chi2_gate_pos', 16.266));
    [~, m_gate_off] = run_single_sim('cf2x', 2, 3, seed, struct('use_ekf', 1, 'uwb_outlier_amp', 0.50, 'chi2_gate_pos', 1e9));

    fprintf('\n[Mahalanobis chi^2 Gate A/B (3x 100ms 50 cm UWB NLOS Bursts on W2)]:\n');
    fprintf('  Gate OFF -> EKF Peak Err = %5.2f cm | Flight RMSE = %.2f cm | Rejected = %d\n', ...
        100*max(vecnorm(m_gate_off.pos_fb - m_gate_off.pos, 2, 2)), m_gate_off.rmse_cm, m_gate_off.ekf_outliers_rejected);
    fprintf('  Gate ON  -> EKF Peak Err = %5.2f cm | Flight RMSE = %.2f cm | Rejected = %d\n', ...
        100*max(vecnorm(m_gate_on.pos_fb - m_gate_on.pos, 2, 2)), m_gate_on.rmse_cm, m_gate_on.ekf_outliers_rejected);

    % Summary statistics
    stats.n_trials = n_total;
    stats.n_survived = sum(tbl.survived);
    stats.survival_pct = 100.0 * mean(tbl.survived);
    stats.rmse_median_cm = median(tbl.rmse_cm);
    stats.rmse_p95_cm = prctile_local(tbl.rmse_cm, 95);
    stats.rmse_max_cm = max(tbl.rmse_cm);
    stats.min_z_worst_m = min(tbl.min_z_m);
    stats.ekf_3sig_cov_mean_pct = mean(tbl.ekf_pos_3sig_cov_pct);
    stats.total_outliers_rejected = sum(tbl.ekf_outliers_rejected);
    stats.gate_ab = struct( ...
        'gate_off_ekf_peak_cm', 100*max(vecnorm(m_gate_off.pos_fb - m_gate_off.pos, 2, 2)), ...
        'gate_on_ekf_peak_cm',  100*max(vecnorm(m_gate_on.pos_fb  - m_gate_on.pos,  2, 2)), ...
        'gate_off_flight_rmse_cm', m_gate_off.rmse_cm, ...
        'gate_on_flight_rmse_cm',  m_gate_on.rmse_cm, ...
        'gate_on_rejected', m_gate_on.ekf_outliers_rejected);

    fid = fopen(fullfile(results_dir, 'monte_carlo_robustness.json'), 'w');
    fprintf(fid, '%s\n', jsonencode(struct('summary', stats, 'trials', table2struct(tbl)), 'PrettyPrint', true));
    fclose(fid);

    mc.table = tbl;
    mc.stats = stats;
    mc.ab_gate_on  = struct('t', m_gate_on.t,  'ekf_err_cm', 100*vecnorm(m_gate_on.pos_fb - m_gate_on.pos, 2, 2), ...
        'sig3_cm', m_gate_on.ekf_pos_3sig_cm, 'nis', m_gate_on.ekf_nis_p, 'rmse_cm', m_gate_on.rmse_cm);
    mc.ab_gate_off = struct('t', m_gate_off.t, 'ekf_err_cm', 100*vecnorm(m_gate_off.pos_fb - m_gate_off.pos, 2, 2), ...
        'sig3_cm', m_gate_off.ekf_pos_3sig_cm, 'nis', m_gate_off.ekf_nis_p, 'rmse_cm', m_gate_off.rmse_cm);
    save(fullfile(results_dir, 'monte_carlo_results.mat'), 'mc', '-v7.3');

    fprintf('Monte Carlo Summary: %d/%d Survived (%.1f%%) | Median RMSE=%.2f cm | P95=%.2f cm | Max=%.2f cm | Worst MinZ=%.2f m | 3sig Cov=%.1f%%\n', ...
        stats.n_survived, stats.n_trials, stats.survival_pct, ...
        stats.rmse_median_cm, stats.rmse_p95_cm, stats.rmse_max_cm, stats.min_z_worst_m, stats.ekf_3sig_cov_mean_pct);
end

function val = prctile_local(x, p)
    xs = sort(x(:));
    n = numel(xs);
    idx = min(n, max(1, ceil((p / 100.0) * n)));
    val = xs(idx);
end
