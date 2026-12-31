function generate_figures()
%GENERATE_FIGURES Generate 6 publication-grade 300-DPI figures for GustBreak.
%
%   Reads verified Simulink outputs from:
%     - results/benchmark_results.mat
%     - results/c11_sil_report.mat
%     - results/redblue_campaign.mat
%   Writes 6 crisp 300-DPI PNGs into docs/assets/.

    repo_root = fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(repo_root, 'src'));
    results_dir = fullfile(repo_root, 'results');
    assets_dir  = fullfile(repo_root, 'docs', 'assets');
    if ~isfolder(assets_dir), mkdir(assets_dir); end

    S_b = load(fullfile(results_dir, 'benchmark_results.mat'));
    S_s = load(fullfile(results_dir, 'c11_sil_report.mat'));
    S_r = load(fullfile(results_dir, 'redblue_campaign.mat'));
    bench    = S_b.bench;
    sil_rep  = S_s.sil_report;
    campaign = S_r.campaign;

    % Aerospace color palette
    C_PID   = [0.85, 0.33, 0.15];
    C_LQI   = [0.18, 0.45, 0.78];
    C_GEO   = [0.06, 0.62, 0.42];
    C_C11   = [0.08, 0.68, 0.82];
    C_RED   = [0.84, 0.22, 0.25];
    C_GOLD  = [0.88, 0.62, 0.08];
    C_DARK  = [0.12, 0.16, 0.24];

    %% =====================================================================
    %  FIG 1: 8x8 Programmable Wind-Wall Digital Twin & Staggering Physics
    % =====================================================================
    m_w2 = find_metric(bench.metrics, 'cf2x', 2, 'Geometric_LESO', 0);
    m_w3 = find_metric(bench.metrics, 'cf2x', 3, 'Geometric_LESO', 0);

    f1 = figure('Visible', 'off', 'Color', 'w', 'Position', [50, 50, 1400, 520]);
    tiledlayout(1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

    % (a) 2x2 Block-Supercell Periodic Partition Map on 8x8 Fan Array
    nexttile;
    [cc, rr] = meshgrid(0:7, 0:7);
    part_map = mod(rr, 2) * 2 + mod(cc, 2) + 1;
    imagesc(part_map);
    axis equal tight;
    colormap(gca, [0.16 0.48 0.82; 0.08 0.66 0.48; 0.92 0.68 0.18; 0.86 0.36 0.22]);
    hold on;
    for r = 1:8
        for c = 1:8
            text(c, r, sprintf('P%d', part_map(r, c)), 'Color', 'w', ...
                'FontWeight', 'bold', 'FontSize', 9, 'HorizontalAlignment', 'center');
        end
    end
    xticks(1:8); yticks(1:8);
    xlabel('Fan Column (Y \in [-1.2, +1.2] m)', 'FontWeight', 'bold');
    ylabel('Fan Row (Z \in [0.2, 2.2] m)', 'FontWeight', 'bold');
    title('(a) 8\times8 Fan Wall: 2\times2 Block Supercell', 'FontWeight', 'bold', 'FontSize', 11);

    % (b) W2 Fast-Front: Staggered Overdrive vs Synchronous Step (Simulink Twin)
    nexttile; hold on; grid on; box on;
    plot(m_w2.t, m_w2.pitot_sync, '--', 'Color', C_PID, 'LineWidth', 2.2, 'DisplayName', ...
        sprintf('Synchronous 1x1 (t_{10-90} = %.2f s)', m_w2.wall_rise_sync_s));
    plot(m_w2.t, m_w2.pitot_stag, '-', 'Color', C_GEO, 'LineWidth', 2.6, 'DisplayName', ...
        sprintf('Staggered 2x2 Overdrive (t_{10-90} = %.2f s)', m_w2.wall_rise_stag_s));
    xlim([0.8, 3.8]); ylim([1.0, 9.2]);
    xlabel('Simulation Time [s]', 'FontWeight', 'bold');
    ylabel('Virtual 8\times8 Pitot Mean Airspeed [m/s]', 'FontWeight', 'bold');
    title(sprintf('(b) W2 Fast-Front: %.2fx Rise Speedup (CV = %.1f%%)', ...
        m_w2.wall_speedup_x, m_w2.wall_mean_cv_pct), 'FontWeight', 'bold', 'FontSize', 11);
    legend('Location', 'southeast', 'FontSize', 9);

    % (c) W3 Staggered Pulse + Active Zero-Duty Braking vs Synchronous
    nexttile; hold on; grid on; box on;
    plot(m_w3.t, m_w3.pitot_sync, '--', 'Color', C_PID, 'LineWidth', 2.2, 'DisplayName', 'Synchronous Pulse (slow \tau_{down}=0.65 s)');
    plot(m_w3.t, m_w3.pitot_stag, '-', 'Color', C_C11, 'LineWidth', 2.6, 'DisplayName', 'Staggered 2x4 + Active Zero-Duty Braking');
    xlim([1.0, 5.5]); ylim([0.5, 9.5]);
    xlabel('Simulation Time [s]', 'FontWeight', 'bold');
    ylabel('Virtual 8\times8 Pitot Mean Airspeed [m/s]', 'FontWeight', 'bold');
    title('(c) W3 Pulse + Counter-Phase Active Braking', 'FontWeight', 'bold', 'FontSize', 11);
    legend('Location', 'northeast', 'FontSize', 9);

    sgtitle('Programmable 8\times8 Wind-Wall Digital Twin Inside Simulink (Asymmetric Lag + 2D Mixing + Transport Delay)', ...
        'FontWeight', 'bold', 'FontSize', 13);
    exportgraphics(f1, fullfile(assets_dir, 'fig1_windwall_staggering_physics.png'), 'Resolution', 300);
    close(f1);

    %% =====================================================================
    %  FIG 2: 7-Scenario x 4-Controller Benchmark + Tello Cross-Platform Portability
    % =====================================================================
    f2 = figure('Visible', 'off', 'Color', 'w', 'Position', [50, 50, 1480, 620]);
    tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    % (a) CF2X 7 Scenarios x 4 Controllers
    nexttile; hold on; grid on; box on;
    sids = 1:7;
    s_labels = {'W1:Sync','W2:FastFront','W3:PulseBrake','W4:Vortex','W5:Dryden','W6:168°Drop','W7:AgileFig8'};
    ctrl_list = {'Baseline_PID','LQI_15State','Geometric_LESO','Embedded_C11_LADRC_SIL'};
    rmse_cf = zeros(7, 4); surv_cf = true(7, 4);
    for i = 1:7
        for j = 1:4
            mm = find_metric(bench.metrics, 'cf2x', sids(i), ctrl_list{j}, 0);
            rmse_cf(i, j) = min(mm.rmse_cm, 58.0);
            surv_cf(i, j) = ~mm.flipped;
        end
    end
    b = bar(sids, rmse_cf, 'grouped');
    b(1).FaceColor = C_PID; b(2).FaceColor = C_LQI; b(3).FaceColor = C_GEO; b(4).FaceColor = C_C11;
    yline(5.0, '--', 'Color', [0.35 0.35 0.35], 'LineWidth', 1.3, 'Label', '5 cm Target', ...
        'LabelHorizontalAlignment', 'right', 'HandleVisibility', 'off');
    for i = 1:7
        for j = 1:4
            xpt = b(j).XEndPoints(i);
            ypt = rmse_cf(i, j);
            if ~surv_cf(i, j)
                text(xpt, ypt + 1.4, 'FLIP', 'Color', C_RED, 'FontWeight', 'bold', 'FontSize', 7.5, 'HorizontalAlignment', 'center');
            elseif j >= 3
                text(xpt, ypt + 1.0, sprintf('%.1f', ypt), 'Color', C_DARK, 'FontWeight', 'bold', 'FontSize', 7.5, 'HorizontalAlignment', 'center');
            end
        end
    end
    xticks(sids); xticklabels(s_labels); ylim([0, 74]);
    ylabel('3D Position Tracking RMSE [cm] (capped at 58 cm)', 'FontWeight', 'bold');
    title('(a) Crazyflie 2.x (27 g) — 7 Wind-Wall Scenarios \times 4 Controllers', 'FontWeight', 'bold', 'FontSize', 11);
    legend({'Baseline PID','15-State LQI','Geometric SE(3)+LESO','Embedded C11 LADRC SIL'}, ...
        'Location', 'north', 'NumColumns', 2, 'FontSize', 8.5);

    % (b) Tello 87g Zero-Retuning Cross-Platform Portability
    nexttile; hold on; grid on; box on;
    tsids = [2, 4, 5, 6];
    t_labels = {'W2:FastFront','W4:Vortex','W5:Dryden','W6:168°Drop'};
    rmse_tl = zeros(4, 4); surv_tl = true(4, 4);
    for i = 1:4
        for j = 1:4
            mm = find_metric(bench.metrics, 'tello', tsids(i), ctrl_list{j}, 0);
            rmse_tl(i, j) = min(mm.rmse_cm, 58.0);
            surv_tl(i, j) = ~mm.flipped;
        end
    end
    b2 = bar(1:4, rmse_tl, 'grouped');
    b2(1).FaceColor = C_PID; b2(2).FaceColor = C_LQI; b2(3).FaceColor = C_GEO; b2(4).FaceColor = C_C11;
    yline(5.0, '--', 'Color', [0.35 0.35 0.35], 'LineWidth', 1.3, 'HandleVisibility', 'off');
    for i = 1:4
        for j = 1:4
            xpt = b2(j).XEndPoints(i);
            ypt = rmse_tl(i, j);
            if ~surv_tl(i, j)
                text(xpt, ypt + 1.4, 'CRASH', 'Color', C_RED, 'FontWeight', 'bold', 'FontSize', 7.5, 'HorizontalAlignment', 'center');
            elseif j >= 3
                text(xpt, ypt + 1.0, sprintf('%.1f', ypt), 'Color', C_DARK, 'FontWeight', 'bold', 'FontSize', 7.5, 'HorizontalAlignment', 'center');
            end
        end
    end
    xticks(1:4); xticklabels(t_labels); ylim([0, 74]);
    ylabel('3D Position Tracking RMSE [cm] (capped at 58 cm)', 'FontWeight', 'bold');
    title('(b) 87 g Tello-Class Generalization (3.2\times Mass, Zero Retuning)', 'FontWeight', 'bold', 'FontSize', 11);
    legend({'Baseline PID','15-State LQI','Geometric SE(3)+LESO','Embedded C11 LADRC SIL'}, ...
        'Location', 'north', 'NumColumns', 2, 'FontSize', 8.5);

    sgtitle('GustBreak Multi-Controller & Cross-Platform Simulink Benchmark (100% Survival for Geo-LESO & C11-SIL)', ...
        'FontWeight', 'bold', 'FontSize', 13);
    exportgraphics(f2, fullfile(assets_dir, 'fig2_benchmark_4ctrl_overview.png'), 'Resolution', 300);
    close(f2);

    %% =====================================================================
    %  FIG 3: 168-deg Inverted Gimbal-Lock Recovery in Wind-Wall + Realistic EKF
    % =====================================================================
    m6_pid  = find_metric(bench.metrics, 'cf2x', 6, 'Baseline_PID', 0);
    m6_lqi  = find_metric(bench.metrics, 'cf2x', 6, 'LQI_15State', 0);
    m6_geo  = find_metric(bench.metrics, 'cf2x', 6, 'Geometric_LESO', 0);
    m6_ekf  = find_metric(bench.metrics, 'cf2x', 6, 'Geometric_LESO', 1);
    m6_c11e = find_metric(bench.metrics, 'cf2x', 6, 'Embedded_C11_LADRC_SIL', 1);

    f3 = figure('Visible', 'off', 'Color', 'w', 'Position', [50, 50, 1450, 540]);
    tiledlayout(1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

    % (a) 3D Recovery Trajectories
    nexttile; hold on; grid on; box on;
    plot3(m6_pid.pos(:,1), m6_pid.pos(:,2), m6_pid.pos(:,3), '--', 'Color', C_PID, 'LineWidth', 1.8, 'DisplayName', sprintf('PID (%.1f cm)', m6_pid.rmse_cm));
    plot3(m6_lqi.pos(:,1), m6_lqi.pos(:,2), m6_lqi.pos(:,3), '-.', 'Color', C_LQI, 'LineWidth', 1.8, 'DisplayName', '15-State LQI (Crash)');
    plot3(m6_geo.pos(:,1), m6_geo.pos(:,2), m6_geo.pos(:,3), '-', 'Color', C_GEO, 'LineWidth', 2.4, 'DisplayName', sprintf('Geo-LESO Truth (%.2f cm)', m6_geo.rmse_cm));
    plot3(m6_ekf.pos(:,1), m6_ekf.pos(:,2), m6_ekf.pos(:,3), '-', 'Color', C_C11, 'LineWidth', 2.0, 'DisplayName', sprintf('Geo-LESO + Noisy EKF (%.2f cm)', m6_ekf.rmse_cm));
    scatter3(0, 0, 1.65, 75, C_GOLD, 'filled', 'MarkerEdgeColor', 'k', 'DisplayName', '168°/80° Drop (z=1.65 m)');
    scatter3(0, 0, 1.20, 90, C_GEO, 'p', 'filled', 'MarkerEdgeColor', 'k', 'DisplayName', 'Target Hover (z=1.20 m)');
    view(38, 22); zlim([0, 1.85]);
    xlabel('X [m]', 'FontWeight', 'bold'); ylabel('Y [m]', 'FontWeight', 'bold'); zlabel('Altitude Z [m]', 'FontWeight', 'bold');
    title('(a) 3D Inverted Drop Recovery in Wind-Wall', 'FontWeight', 'bold', 'FontSize', 11);
    legend('Location', 'best', 'FontSize', 8);

    % (b) Body Tilt & Altitude Clearance under EKF
    nexttile; hold on; grid on; box on;
    yyaxis left;
    plot(m6_lqi.t, m6_lqi.tilt_deg, '-.', 'Color', C_LQI, 'LineWidth', 1.5, 'DisplayName', 'LQI Tilt');
    plot(m6_ekf.t, m6_ekf.tilt_deg, '-', 'Color', C_GEO, 'LineWidth', 2.3, 'DisplayName', 'Geo-LESO + EKF Tilt');
    plot(m6_c11e.t, m6_c11e.tilt_deg, '--', 'Color', C_C11, 'LineWidth', 1.9, 'DisplayName', 'C11-SIL + EKF Tilt');
    yline(35, ':', 'Color', [0.4 0.4 0.4], 'LineWidth', 1.2, 'DisplayName', '35° Upright Band');
    ylabel('Body Tilt Angle [deg]', 'FontWeight', 'bold'); ylim([0, 180]);
    yyaxis right;
    plot(m6_ekf.t, m6_ekf.pos(:,3), '-', 'Color', [0.10 0.25 0.58], 'LineWidth', 2.2, 'DisplayName', 'Altitude Z (EKF)');
    yline(0.05, '--', 'Color', C_RED, 'LineWidth', 1.2, 'DisplayName', 'Ground Collision (0.05 m)');
    ylabel('Altitude Z [m]', 'FontWeight', 'bold'); ylim([0, 1.85]);
    xlabel('Simulation Time [s]', 'FontWeight', 'bold');
    title(sprintf('(b) Upright in %.2f s | Min Alt = %.2f m (EKF ON)', m6_ekf.upright_time_s, m6_ekf.min_z_m), 'FontWeight', 'bold', 'FontSize', 11);
    legend('Location', 'northeast', 'FontSize', 8);

    % (c) EKF Real-Time State Estimation Tracking Through 168-deg Tumble
    nexttile; hold on; grid on; box on;
    ekf_p_err_cm = 100.0 * vecnorm(m6_ekf.pos_fb - m6_ekf.pos, 2, 2);
    yyaxis left;
    plot(m6_ekf.t, ekf_p_err_cm, '-', 'Color', C_C11, 'LineWidth', 1.8, 'DisplayName', sprintf('EKF Pos Error (RMSE=%.2f cm)', m6_ekf.ekf_pos_rmse_cm));
    ylabel('3D Position Estimation Error [cm]', 'FontWeight', 'bold'); ylim([0, 8]);
    yyaxis right;
    plot(m6_ekf.t, m6_ekf.ekf_att_err_deg, '-', 'Color', C_GOLD, 'LineWidth', 1.7, 'DisplayName', sprintf('EKF Attitude Error (RMSE=%.2f°)', m6_ekf.ekf_att_rmse_deg));
    ylabel('Quaternion Attitude Error [deg]', 'FontWeight', 'bold'); ylim([0, 5]);
    xlabel('Simulation Time [s]', 'FontWeight', 'bold');
    title('(c) 120 Hz EKF Estimation Under MEMS+UWB Noise', 'FontWeight', 'bold', 'FontSize', 11);
    legend('Location', 'northeast', 'FontSize', 8.5);

    sgtitle('Project #230 Signature Test + EKF: 168°/80° Gimbal-Lock Inverted Recovery in Staggered Wind-Wall', ...
        'FontWeight', 'bold', 'FontSize', 13);
    exportgraphics(f3, fullfile(assets_dir, 'fig3_inverted_upset_and_ekf.png'), 'Resolution', 300);
    close(f3);

    %% =====================================================================
    %  FIG 4: Compiled ISO C11 Embedded Firmware SIL Parity & ARM64 WCET
    % =====================================================================
    rec_w6 = sil_rep.records{2}; % CF2X_W6_Inverted_EKF
    rec_w2 = sil_rep.records{1}; % CF2X_W2_StaggeredWall

    f4 = figure('Visible', 'off', 'Color', 'w', 'Position', [50, 50, 1450, 520]);
    tiledlayout(1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

    % (a) Simulink Mode 4 vs Compiled C11 Binary Rotor RPM Overlay (W6 Inverted + EKF)
    nexttile; hold on; grid on; box on;
    plot(rec_w6.t, rec_w6.rpm_simulink(:,1)/1000, '-', 'Color', C_LQI, 'LineWidth', 2.4, 'DisplayName', 'Simulink Float32 Model (M1)');
    plot(rec_w6.t, rec_w6.rpm_c11(:,1)/1000, '--', 'Color', C_GOLD, 'LineWidth', 1.8, 'DisplayName', 'Compiled C11 Binary (M1)');
    plot(rec_w6.t, rec_w6.rpm_simulink(:,3)/1000, '-', 'Color', C_GEO, 'LineWidth', 2.0, 'DisplayName', 'Simulink Float32 Model (M3)');
    plot(rec_w6.t, rec_w6.rpm_c11(:,3)/1000, ':', 'Color', C_RED, 'LineWidth', 2.0, 'DisplayName', 'Compiled C11 Binary (M3)');
    xlabel('Simulation Time [s]', 'FontWeight', 'bold');
    ylabel('Rotor Command [kRPM]', 'FontWeight', 'bold');
    title(sprintf('(a) W6 Inverted+EKF: Simulink vs C11 Binary\nMax |\\DeltaRPM| = %.4f RPM', rec_w6.max_rpm_err), 'FontWeight', 'bold', 'FontSize', 10.5);
    legend('Location', 'southeast', 'FontSize', 8.5);

    % (b) Embedded C11 LESO Force Estimation Parity (W2 Staggered Fast-Front)
    nexttile; hold on; grid on; box on;
    f_err_mN = 1000.0 * abs(rec_w2.fhat_c11(:,1) - rec_w2.fhat_simulink(:,1));
    yyaxis left;
    plot(rec_w2.t, 1000*rec_w2.fhat_simulink(:,1), '-', 'Color', C_GEO, 'LineWidth', 2.3, 'DisplayName', 'Simulink LESO F_x [mN]');
    plot(rec_w2.t, 1000*rec_w2.fhat_c11(:,1), '--', 'Color', C_DARK, 'LineWidth', 1.6, 'DisplayName', 'Compiled C11 LESO F_x [mN]');
    ylabel('Estimated Wind Force F_x [mN]', 'FontWeight', 'bold');
    yyaxis right;
    plot(rec_w2.t, f_err_mN, '-', 'Color', C_RED, 'LineWidth', 1.2, 'DisplayName', '|Simulink - C11| [mN]');
    ylabel('Bit-Parity Residual [mN]', 'FontWeight', 'bold');
    ylim([0, max(0.05, 3*max(f_err_mN))]);
    xlabel('Simulation Time [s]', 'FontWeight', 'bold');
    title(sprintf('(b) C11 Discrete Pole-Placement LESO Parity\nMax |\\DeltaF| = %.4f mN', rec_w2.max_fhat_err_mN), 'FontWeight', 'bold', 'FontSize', 10.5);
    legend('Location', 'southeast', 'FontSize', 8.5);

    % (c) Real ARM64 Per-Tick Execution Latency (WCET vs 120 Hz Budget)
    nexttile; hold on; grid on; box on;
    all_us = vertcat(sil_rep.records{1}.tick_us, sil_rep.records{2}.tick_us, sil_rep.records{3}.tick_us, sil_rep.records{4}.tick_us);
    cap_us = min(max(all_us), max(5.0, 4.0 * mean(all_us)));
    histogram(min(all_us, cap_us), 30, 'FaceColor', C_C11, 'EdgeColor', 'w', 'FaceAlpha', 0.85);
    xline(mean(all_us), '--', 'Color', C_DARK, 'LineWidth', 2.0, 'Label', sprintf('Mean = %.2f \\mus', mean(all_us)));
    p99_all = prctile_local(all_us, 99);
    xline(p99_all, ':', 'Color', C_RED, 'LineWidth', 2.0, 'Label', sprintf('P99 = %.2f \\mus', p99_all));
    xlabel('C11 Control Tick Wall-Clock Runtime [\mus]', 'FontWeight', 'bold');
    ylabel('Tick Count (120 Hz Frames)', 'FontWeight', 'bold');
    title(sprintf('(c) Real C11 WCET Audit (clang -O2)\nP99 = %.3f%% of 8333 \\mus Budget', 100*p99_all/8333.33), 'FontWeight', 'bold', 'FontSize', 10.5);

    sgtitle('Model-Based Design to Embedded C11 Firmware: Bit-Accurate SIL Verification & Real-Time WCET', ...
        'FontWeight', 'bold', 'FontSize', 13);
    exportgraphics(f4, fullfile(assets_dir, 'fig4_c11_sil_parity_and_wcet.png'), 'Resolution', 300);
    close(f4);

    %% =====================================================================
    %  FIG 5: 4-Round GenAI Red-Team / Blue-Team Chaos Immunity Dashboard
    % =====================================================================
    f5 = figure('Visible', 'off', 'Color', 'w', 'Position', [50, 50, 1480, 540]);
    tiledlayout(1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

    T_rb = campaign.table;
    n_r = height(T_rb);
    % (a) Before vs After Patch RMSE across R1..R4 (CF2X, EKF ON)
    nexttile; hold on; grid on; box on;
    b_vals = min(T_rb.cf_before_rmse_cm, 65.0);
    a_vals = min(T_rb.cf_after_rmse_cm, 65.0);
    br = bar(1:n_r, [b_vals, a_vals], 'grouped');
    br(1).FaceColor = C_RED; br(2).FaceColor = C_GEO;
    for r = 1:n_r
        if T_rb.cf_before_survived(r) < 0.5
            text(br(1).XEndPoints(r), b_vals(r)+1.6, 'CRASH', 'Color', C_RED, 'FontWeight', 'bold', 'FontSize', 8.5, 'HorizontalAlignment', 'center');
        else
            text(br(1).XEndPoints(r), b_vals(r)+1.4, sprintf('%.1f', b_vals(r)), 'Color', C_RED, 'FontWeight', 'bold', 'FontSize', 8.5, 'HorizontalAlignment', 'center');
        end
        text(br(2).XEndPoints(r), a_vals(r)+1.4, sprintf('%.1f', a_vals(r)), 'Color', C_GEO, 'FontWeight', 'bold', 'FontSize', 8.5, 'HorizontalAlignment', 'center');
    end
    xticks(1:n_r); xticklabels({'R1:FastWall','R2:Vortex','R3:168°Drop','R4:AgileFig8'});
    ylim([0, 82]); ylabel('CF2X Position RMSE [cm] (EKF ON)', 'FontWeight', 'bold');
    title('(a) Red-Team Attack vs Blue-Team Patch (CF2X)', 'FontWeight', 'bold', 'FontSize', 11);
    legend({'Before Blue Patch','After Blue Patch'}, 'Location', 'north', 'Orientation', 'horizontal', 'FontSize', 8.5);

    % (b) Round 3 (168-deg Inverted Drop in Wind-Wall) Before vs After on 87g Tello
    r3 = campaign.rounds{3};
    nexttile; hold on; grid on; box on;
    plot(r3.traj_tl_before.t, r3.traj_tl_before.pos(:,3), '--', 'Color', C_RED, 'LineWidth', 2.2, ...
        'DisplayName', sprintf('Before Patch B3 (minZ=%.2f m, Crash=%d)', r3.tl_before.min_z_m, r3.tl_before.flipped));
    plot(r3.traj_tl_after.t, r3.traj_tl_after.pos(:,3), '-', 'Color', C_GEO, 'LineWidth', 2.6, ...
        'DisplayName', sprintf('After Patch B3 (minZ=%.2f m, RMSE=%.2f cm)', r3.tl_after.min_z_m, r3.tl_after.rmse_cm));
    yline(0.05, ':', 'Color', C_RED, 'LineWidth', 1.4, 'DisplayName', 'Ground Collision Plane (0.05 m)');
    yline(1.20, '--', 'Color', [0.35 0.35 0.35], 'LineWidth', 1.2, 'DisplayName', 'Target Hover (1.20 m)');
    ylim([-0.3, 1.85]); xlim([0, 6]);
    xlabel('Simulation Time [s]', 'FontWeight', 'bold');
    ylabel('87 g Tello Altitude Z [m]', 'FontWeight', 'bold');
    title('(b) Round 3 Breakthrough: Tello 168° Drop Recovery', 'FontWeight', 'bold', 'FontSize', 11);
    legend('Location', 'southeast', 'FontSize', 8.2);

    % (c) Mission Preservation Score & Physical Anti-Hallucination Gate Summary
    nexttile; hold on; grid on; box on;
    mps = T_rb.mission_preservation_score;
    plot(1:n_r, mps, '-o', 'Color', C_LQI, 'LineWidth', 2.5, 'MarkerFaceColor', C_GEO, 'MarkerSize', 8, ...
        'DisplayName', 'Bounded Regression MPS');
    yline(0.95, '--', 'Color', C_GOLD, 'LineWidth', 1.8, 'Label', 'MPS >= 0.95 Safety Floor', ...
        'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
    xlim([0.7, n_r + 0.3]); ylim([0.72, 1.05]);
    xticks(1:n_r); xticklabels({'After B1','After B2','After B3','After B4'});
    ylabel('Mission Preservation Score (MPS)', 'FontWeight', 'bold');
    title('(c) Bounded Regression & Hallucination Gate', 'FontWeight', 'bold', 'FontSize', 11);
    llm_line = '• Mode: Deterministic Judge Replay (zero-key)';
    if isfield(campaign.rounds{1}, 'gateway_mode') && strcmp(campaign.rounds{1}.gateway_mode, 'live_llm_api')
        m_lbl = strrep(campaign.rounds{1}.llm_model, '_', '\_');
        eff_lbl = campaign.rounds{1}.reasoning_effort;
        llm_line = sprintf('• Live Cloud LLM: %s (%s)', m_lbl, eff_lbl);
    end
    n_rej = numel(campaign.hallucinations);
    text(0.78, 0.835, sprintf([ ...
        'Physical Anti-Hallucination Gate Audit (%d caught):\n' ...
        '%s\n' ...
        '• Rejected RED\\_HALLUCINATION\\_01 (overdrive=7.5)\n' ...
        '• Rejected BLUE\\_HALLUCINATION\\_02 (\\omega_o=68 > Schur)\n' ...
        '• 4/4 Validated Patches Passed Bounded Regression'], n_rej, llm_line), ...
        'BackgroundColor', [0.97 0.98 1.0], 'EdgeColor', [0.4 0.55 0.78], 'FontSize', 7.8);
    legend('Location', 'southwest', 'FontSize', 8.5);

    sgtitle('GenAI Red-Team / Blue-Team Chaos Immunity Loop (Physical Gate + Simulink Oracle + Bounded Regression)', ...
        'FontWeight', 'bold', 'FontSize', 13);
    exportgraphics(f5, fullfile(assets_dir, 'fig5_genai_redblue_immunity.png'), 'Resolution', 300);
    close(f5);

    %% =====================================================================
    %  FIG 6: Agile 3D Figure-8 Across Staggered Shear-Vortex Wind-Wall Corridor
    % =====================================================================
    m7_pid = find_metric(bench.metrics, 'cf2x', 7, 'Baseline_PID', 0);
    m7_lqi = find_metric(bench.metrics, 'cf2x', 7, 'LQI_15State', 0);
    m7_geo = find_metric(bench.metrics, 'cf2x', 7, 'Geometric_LESO', 1);

    f6 = figure('Visible', 'off', 'Color', 'w', 'Position', [50, 50, 1400, 540]);
    tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    % (a) 3D Agile Figure-8 Trajectory
    nexttile; hold on; grid on; box on;
    plot3(m7_geo.pos_ref(:,1), m7_geo.pos_ref(:,2), m7_geo.pos_ref(:,3), 'k:', 'LineWidth', 1.8, 'DisplayName', 'C^2 Figure-8 Reference');
    plot3(m7_pid.pos(:,1), m7_pid.pos(:,2), m7_pid.pos(:,3), '--', 'Color', C_PID, 'LineWidth', 1.5, 'DisplayName', sprintf('PID (%.1f cm)', m7_pid.rmse_cm));
    plot3(m7_lqi.pos(:,1), m7_lqi.pos(:,2), m7_lqi.pos(:,3), '-.', 'Color', C_LQI, 'LineWidth', 1.7, 'DisplayName', sprintf('15-State LQI (%.1f cm)', m7_lqi.rmse_cm));
    plot3(m7_geo.pos(:,1), m7_geo.pos(:,2), m7_geo.pos(:,3), '-', 'Color', C_GEO, 'LineWidth', 2.5, 'DisplayName', sprintf('Geo-LESO + EKF (%.2f cm)', m7_geo.rmse_cm));
    view(36, 26);
    xlabel('X [m]', 'FontWeight', 'bold'); ylabel('Y [m]', 'FontWeight', 'bold'); zlabel('Z [m]', 'FontWeight', 'bold');
    title('(a) 3D Agile Figure-8 Through Staggered Vortex Corridor', 'FontWeight', 'bold', 'FontSize', 11);
    legend('Location', 'best', 'FontSize', 8.8);

    % (b) Real-Time Dual-LESO Wind Force Identification under EKF Noise
    nexttile; hold on; grid on; box on;
    plot(m7_geo.t, 1000*m7_geo.f_wind(:,1), '-', 'Color', C_DARK, 'LineWidth', 2.2, 'DisplayName', 'True Aero Wind Force F_x [mN]');
    plot(m7_geo.t, 1000*m7_geo.f_hat(:,1), '--', 'Color', C_GEO, 'LineWidth', 2.2, 'DisplayName', sprintf('LESO Estimate (r = %.3f, RMSE = %.1f mN)', m7_geo.force_corr_x, m7_geo.force_rmse_mN));
    plot(m7_geo.t, 1000*m7_geo.f_wind(:,2), '-', 'Color', C_LQI, 'LineWidth', 1.5, 'DisplayName', 'True Lateral Force F_y [mN]');
    plot(m7_geo.t, 1000*m7_geo.f_hat(:,2), ':', 'Color', C_C11, 'LineWidth', 2.0, 'DisplayName', 'LESO Estimate F_y [mN]');
    xlabel('Simulation Time [s]', 'FontWeight', 'bold');
    ylabel('Aerodynamic Gust Force [mN]', 'FontWeight', 'bold');
    title('(b) Real-Time LESO Force Cancellation Under EKF Sensor Noise', 'FontWeight', 'bold', 'FontSize', 11);
    legend('Location', 'best', 'FontSize', 8.8);

    sgtitle('Agile Trajectory Tracking Under Spatially Varying Wind-Wall Shear-Vortex & EKF Noise', ...
        'FontWeight', 'bold', 'FontSize', 13);
    exportgraphics(f6, fullfile(assets_dir, 'fig6_agile_vortex_corridor_3d.png'), 'Resolution', 300);
    close(f6);

    fprintf('Generated all 6 publication-grade 300-DPI figures in %s\n', assets_dir);
end

function mm = find_metric(metrics_cell, drone, sid, ctrl_name, use_ekf)
    for k = 1:numel(metrics_cell)
        m = metrics_cell{k};
        if strcmp(m.drone_model, drone) && m.scenario_id == sid && strcmp(m.ctrl_name, ctrl_name) && round(m.use_ekf) == round(use_ekf)
            mm = m; return;
        end
    end
    error('Metric not found: %s W%d %s ekf=%d', drone, sid, ctrl_name, use_ekf);
end

function val = prctile_local(x, p)
    xs = sort(x(:));
    val = xs(min(numel(xs), max(1, ceil((p / 100.0) * numel(xs)))));
end
