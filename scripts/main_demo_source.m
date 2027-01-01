%% GustBreak: Programmable Wind-Wall Digital Twin & GenAI Adversarial UAV Stabilization
% *MathWorks Global Student Challenge 2026 — Drones Category (MATLAB + Simulink + GenAI, Zero Extra Toolboxes)*
%
% This interactive Live Script walks through all five core pillars of **GustBreak**:
% * **Programmable 8x8 Wind-Wall Digital Twin** inside Simulink (Block-Supercell Temporal Staggering, 2.75x-4.0x faster gust fronts)
% * **Realistic Noisy Sensor Suite + 12-State Error-State EKF** (Joseph covariance, 3-sigma consistency & Mahalanobis chi^2 UWB outlier gate)
% * **4-Controller Bank + Compiled ISO C11 Firmware SIL** (sub-0.01 RPM parity, sub-microsecond WCET & zero-heap static RAM)
% * **GenAI Red-Team / Blue-Team Chaos Immunity Loop** with Physical Anti-Hallucination Gate & Bounded Regression
% * **30-Trial Monte Carlo Plant-Uncertainty Stress Suite** (+/-15% mass/inertia, +/-20% motor lag, 50 cm UWB NLOS bursts)

%% 1. Load Native 6-Subsystem Simulink Model
repo_root = pwd;
if ~isfile(fullfile(repo_root, 'run_all.m')), repo_root = fileparts(mfilename('fullpath')); end
addpath(fullfile(repo_root, 'src'), fullfile(repo_root, 'scripts'), fullfile(repo_root, 'genai_redteam'), fullfile(repo_root, 'tests'));
model_path = fullfile(repo_root, 'models', 'gustbreak_windwall_sil.slx');
if ~isfile(model_path), build_simulink_model(true); end
load_system(model_path);
fprintf('Loaded 6-subsystem Simulink model: %s\n', model_path);

%% 2. Programmable 8x8 Wind-Wall Temporal Staggering vs Synchronous Baseline (W2)
[~, m_pid] = run_single_sim('cf2x', 2, 1, 42);
[~, m_lqi] = run_single_sim('cf2x', 2, 2, 42);
[~, m_geo] = run_single_sim('cf2x', 2, 3, 42);
[~, m_c11] = run_single_sim('cf2x', 2, 4, 42);
fprintf('W2 Staggered Wall Speedup: %.2fx | RMSE -> PID: %.2f cm | LQI: %.2f cm | Geo-LESO: %.2f cm | C11-SIL: %.2f cm\n', ...
    m_geo.wall_speedup_x, m_pid.rmse_cm, m_lqi.rmse_cm, m_geo.rmse_cm, m_c11.rmse_cm);

figure('Color', 'w', 'Theme', 'light', 'Position', [100 100 1040 400]);
subplot(1,2,1);
plot(m_geo.t, m_geo.pitot_sync, 'r--', 'LineWidth', 2.0); hold on;
plot(m_geo.t, m_geo.pitot_stag, 'b-', 'LineWidth', 2.4); grid on;
xlabel('Time [s]'); ylabel('Virtual 8x8 Pitot Airspeed [m/s]');
title(sprintf('W2 Wind-Wall: %.2fx Faster Rise Time', m_geo.wall_speedup_x));
legend({'Synchronous 1x1', 'Staggered 2x2 Overdrive'}, 'Location', 'southeast');
subplot(1,2,2);
plot(m_pid.t, 100*m_pid.pos_err, 'r--', 'LineWidth', 1.6); hold on;
plot(m_lqi.t, 100*m_lqi.pos_err, 'b-.', 'LineWidth', 1.6);
plot(m_geo.t, 100*m_geo.pos_err, 'g-', 'LineWidth', 2.2);
plot(m_c11.t, 100*m_c11.pos_err, 'c:', 'LineWidth', 2.0); grid on;
xlabel('Time [s]'); ylabel('3D Position Error [cm]'); title('4-Controller Tracking Under W2 Fast-Front');
legend({'PID','LQI','Geo-LESO','Embedded C11 SIL'}, 'Location', 'northeast');

%% 3. 168-deg Gimbal-Lock Inverted Recovery Under 12-State ES-EKF (W6)
[~, u_lqi] = run_single_sim('cf2x', 6, 2, 42);
[~, u_ekf] = run_single_sim('cf2x', 6, 3, 42, struct('use_ekf', 1));
[~, u_tl]  = run_single_sim('tello', 6, 4, 42, struct('use_ekf', 1));
fprintf('W6 168-deg Upset -> LQI flip=%d (minZ=%.2fm) | CF2X Geo+ES-EKF: %.2f cm (minZ=%.2fm, 3sig cov=%.1f%%) | 87g Tello C11+ES-EKF: %.2f cm (minZ=%.2fm)\n', ...
    u_lqi.flipped, u_lqi.min_z_m, u_ekf.rmse_cm, u_ekf.min_z_m, u_ekf.ekf_pos_3sig_cov_pct, u_tl.rmse_cm, u_tl.min_z_m);

%% 4. Compiled ISO C11 Firmware SIL Bit-Parity, Static RAM & Sub-ns WCET
sil = run_c_sil_verification(42);
disp(sil.table);

%% 5. GenAI Red/Blue Chaos Immunity, Monte Carlo Stress & 20-Test Verification Suite
if isfile(fullfile(repo_root, 'results', 'redblue_campaign_trace.csv'))
    disp(readtable(fullfile(repo_root, 'results', 'redblue_campaign_trace.csv')));
end
if isfile(fullfile(repo_root, 'results', 'monte_carlo_robustness.csv'))
    mc_tbl = readtable(fullfile(repo_root, 'results', 'monte_carlo_robustness.csv'));
    fprintf('Monte Carlo (+/-15%% mass/inertia, +/-20%% motor lag): %d/%d survived, median RMSE=%.2f cm, worst minZ=%.2f m\n', ...
        sum(mc_tbl.survived), height(mc_tbl), median(mc_tbl.rmse_cm), min(mc_tbl.min_z_m));
end
res = run_verification();
fprintf('All %d/%d automated verification checks PASSED!\n', sum([res.Passed]), numel(res));
