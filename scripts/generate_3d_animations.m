function generate_3d_animations()
%GENERATE_3D_ANIMATIONS Render 3 high-contrast 3D Wind-Wall + UAV Simulink playback clips (MP4).
%
%   Outputs in results/animations/:
%     1. clip_windwall_stagger.mp4  - W2 2x2 Staggered Fast-Front Wind-Wall (PID vs Geo-LESO)
%     2. clip_redblue_upset.mp4     - R3 87g Tello 168-deg Inverted Drop (Before vs After Blue Patch)
%     3. clip_agile_vortex.mp4      - W7 Agile 3D Figure-8 in Vortex Corridor (EKF ON)

    repo_root = fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(repo_root, 'src'));
    results_dir = fullfile(repo_root, 'results');
    anim_dir    = fullfile(results_dir, 'animations');
    if ~isfolder(anim_dir), mkdir(anim_dir); end

    S_b = load(fullfile(results_dir, 'benchmark_results.mat'));
    S_r = load(fullfile(results_dir, 'redblue_campaign.mat'));
    bench    = S_b.bench;
    campaign = S_r.campaign;

    % Clip 1: W2 Staggered Wind-Wall (CF2X PID vs Geo-LESO)
    m2_pid = find_m(bench.metrics, 'cf2x', 2, 'Baseline_PID', 0);
    m2_geo = find_m(bench.metrics, 'cf2x', 2, 'Geometric_LESO', 0);
    render_clip(fullfile(anim_dir, 'clip_windwall_stagger.mp4'), ...
        'W2: 2x2 Block-Supercell Staggered Wind-Wall (CF2X, 120 Hz)', ...
        'Baseline PID', m2_pid, 'Geometric SE(3)+LESO', m2_geo, 0.14);

    % Clip 2: Red/Blue R3 (87g Tello 168-deg Inverted Drop, EKF ON)
    r3 = campaign.rounds{3};
    render_clip(fullfile(anim_dir, 'clip_redblue_upset.mp4'), ...
        'Red/Blue R3: 87 g Tello 168° Gimbal-Lock Drop in Wind-Wall (EKF ON)', ...
        'Before Blue Patch B3 (Crash)', r3.traj_tl_before, ...
        'After Blue Patch B3 (Recovered)', r3.traj_tl_after, 0.18);

    % Clip 3: W7 Agile 3D Figure-8 in Staggered Vortex Corridor (EKF ON)
    m7_pid = find_m(bench.metrics, 'cf2x', 7, 'Baseline_PID', 0);
    m7_geo = find_m(bench.metrics, 'cf2x', 7, 'Geometric_LESO', 1);
    render_clip(fullfile(anim_dir, 'clip_agile_vortex.mp4'), ...
        'W7: Agile 3D Figure-8 Through Staggered Vortex Corridor (EKF ON)', ...
        'Baseline PID', m7_pid, 'Geometric SE(3)+LESO + EKF', m7_geo, 0.14);

    fprintf('Rendered all 3 Simulink 3D animation clips in %s\n', anim_dir);
end

function render_clip(out_mp4, banner, label_a, ta, label_b, tb, arm_vis)
    fps = 24;
    t = tb.t(:);
    t_end = t(end);
    n_frames = round(t_end * fps);
    idx_frames = round(linspace(1, numel(t), n_frames));

    vw = VideoWriter(out_mp4, 'MPEG-4');
    vw.FrameRate = fps;
    vw.Quality = 92;
    open(vw);

    fig = figure('Visible', 'off', 'Color', [0.06 0.09 0.15], 'Position', [50, 50, 1280, 720]);
    ax3 = axes('Parent', fig, 'Position', [0.05 0.10 0.56 0.78], ...
        'Color', [0.08 0.12 0.20], 'XColor', [0.78 0.85 0.94], 'YColor', [0.78 0.85 0.94], 'ZColor', [0.78 0.85 0.94]);
    ax_w = axes('Parent', fig, 'Position', [0.67 0.54 0.29 0.33], ...
        'Color', [0.08 0.12 0.20], 'XColor', [0.78 0.85 0.94], 'YColor', [0.78 0.85 0.94]);
    ax_e = axes('Parent', fig, 'Position', [0.67 0.11 0.29 0.33], ...
        'Color', [0.08 0.12 0.20], 'XColor', [0.78 0.85 0.94], 'YColor', [0.78 0.85 0.94]);

    err_a = 100.0 * vecnorm(ta.pos - ta.pos_ref, 2, 2);
    err_b = 100.0 * vecnorm(tb.pos - tb.pos_ref, 2, 2);

    % Wind-wall panel vertices at x = -1.1 m
    [wy, wz] = meshgrid(linspace(-0.9, 0.9, 8), linspace(0.25, 1.95, 8));
    wx = -1.05 * ones(size(wy));

    for fi = 1:n_frames
        k = idx_frames(fi);
        ka = min(k, numel(ta.t));
        u_now = tb.pitot_stag(k);

        % --- Left: 3D Wind-Wall + Dual Drone Arena ---
        cla(ax3); hold(ax3, 'on'); grid(ax3, 'on');
        % Draw 8x8 Wind-Wall Plane colored by live Pitot velocity
        c_val = min(1.0, max(0.0, u_now / 10.0));
        surf(ax3, wx, wy, wz, c_val * ones(size(wx)), 'FaceAlpha', 0.28, 'EdgeColor', [0.22 0.45 0.72], 'EdgeAlpha', 0.45);
        colormap(ax3, turbo); caxis(ax3, [0, 1]);

        % Animated wind streamlines flowing +X from wall
        for ry = [-0.55, 0.0, 0.55]
            for rz = [0.65, 1.25, 1.70]
                x0 = -1.0 + mod(t(k) * max(1.0, 0.45 * u_now) + 0.3*(ry+rz), 1.9);
                plot3(ax3, [x0, x0 + 0.26], [ry, ry], [rz, rz], '-', 'Color', [0.25 0.78 0.98 0.55], 'LineWidth', 1.3);
            end
        end

        % Reference path & trajectories
        plot3(ax3, tb.pos_ref(:,1), tb.pos_ref(:,2), tb.pos_ref(:,3), ':', 'Color', [0.65 0.72 0.82], 'LineWidth', 1.2);
        plot3(ax3, ta.pos(1:ka,1), ta.pos(1:ka,2), max(0, ta.pos(1:ka,3)), '--', 'Color', [0.96 0.40 0.28], 'LineWidth', 1.8);
        plot3(ax3, tb.pos(1:k,1),  tb.pos(1:k,2),  max(0, tb.pos(1:k,3)),  '-',  'Color', [0.14 0.86 0.58], 'LineWidth', 2.4);

        % Draw 3D X-frame quadrotors
        draw_quad(ax3, [ta.pos(ka,1); ta.pos(ka,2); max(0.02, ta.pos(ka,3))], ta.quat(ka,:)', arm_vis, [0.96 0.40 0.28]);
        draw_quad(ax3, [tb.pos(k,1);  tb.pos(k,2);  max(0.02, tb.pos(k,3))],  tb.quat(k,:)',  arm_vis, [0.14 0.86 0.58]);

        xlim(ax3, [-1.15, 1.15]); ylim(ax3, [-1.0, 1.0]); zlim(ax3, [0.0, 2.05]);
        view(ax3, 32 + 10*sin(0.35*t(k)), 22);
        xlabel(ax3, 'X [m]'); ylabel(ax3, 'Y [m]'); zlabel(ax3, 'Z [m]');
        title(ax3, sprintf('%s   |   t = %.2f s   |   Wind-Wall = %.1f m/s', banner, t(k), u_now), ...
            'Color', [0.94 0.97 1.0], 'FontSize', 11, 'FontWeight', 'bold');

        % --- Top Right: Wind-Wall Staggered vs Sync Airspeed ---
        cla(ax_w); hold(ax_w, 'on'); grid(ax_w, 'on');
        plot(ax_w, t(1:k), tb.pitot_sync(1:k), '--', 'Color', [0.96 0.52 0.30], 'LineWidth', 1.6);
        plot(ax_w, t(1:k), tb.pitot_stag(1:k), '-',  'Color', [0.22 0.82 0.98], 'LineWidth', 2.2);
        xlim(ax_w, [0, t_end]); ylim(ax_w, [0, 10.5]);
        ylabel(ax_w, 'Pitot [m/s]', 'Color', 'w');
        title(ax_w, 'Wind-Wall: Staggered (Cyan) vs Sync (Orange)', 'Color', 'w', 'FontSize', 9.5);

        % --- Bottom Right: Live 3D Position Error ---
        cla(ax_e); hold(ax_e, 'on'); grid(ax_e, 'on');
        plot(ax_e, ta.t(1:ka), min(err_a(1:ka), 90), '--', 'Color', [0.96 0.40 0.28], 'LineWidth', 1.8);
        plot(ax_e, t(1:k),     min(err_b(1:k),  90), '-',  'Color', [0.14 0.86 0.58], 'LineWidth', 2.2);
        yline(ax_e, 5.0, ':', 'Color', [0.96 0.80 0.24], 'LineWidth', 1.2);
        xlim(ax_e, [0, t_end]); ylim(ax_e, [0, 65]);
        xlabel(ax_e, 'Time [s]', 'Color', 'w'); ylabel(ax_e, '3D Error [cm]', 'Color', 'w');
        title(ax_e, sprintf('%s vs %s', label_a, label_b), 'Color', 'w', 'FontSize', 9.0);

        drawnow limitrate;
        writeVideo(vw, getframe(fig));
    end

    close(vw);
    close(fig);
end

function draw_quad(ax, p, q, L, col)
    R = quat_to_rotm(q);
    d = L / sqrt(2.0);
    arms = [d, -d, -d, d; -d, -d, d, d; 0, 0, 0, 0];
    pts = repmat(p, 1, 4) + R * arms;
    plot3(ax, [pts(1,1), pts(1,3)], [pts(2,1), pts(2,3)], [pts(3,1), pts(3,3)], '-', 'Color', col, 'LineWidth', 3.0);
    plot3(ax, [pts(1,2), pts(1,4)], [pts(2,2), pts(2,4)], [pts(3,2), pts(3,4)], '-', 'Color', col, 'LineWidth', 3.0);
    scatter3(ax, pts(1,:), pts(2,:), pts(3,:), 32, col, 'filled', 'MarkerEdgeColor', 'w');
    % Thrust axis arrow (+b3)
    b3 = R(:,3);
    p_tip = p + 0.9 * L * b3;
    plot3(ax, [p(1), p_tip(1)], [p(2), p_tip(2)], [p(3), p_tip(3)], '-', 'Color', [0.98 0.86 0.28], 'LineWidth', 2.0);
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
