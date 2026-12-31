function sc = get_scenario_config(scenario_id, seed, red_attack)
%GET_SCENARIO_CONFIG Deterministic configurations for 7 standardized + 1 GenAI Red-Team scenarios.
%
%   Scenarios (100% synthetic analytical & open-source fan-club Wind-Wall physics):
%     1 / 'sync_windwall_step'    : Synchronous 1x1 Wind-Wall step baseline (slow tau_up rise)
%     2 / 'staggered_fast_front'  : 2x2 Block-Supercell Temporal Staggering + 2.5x Overdrive fast front
%     3 / 'staggered_pulse_brake' : 2x4 Supercell sharp pulse + active zero-duty braking
%     4 / 'shear_vortex_donut'    : Annular vortex donut + strong vertical shear gradient
%     5 / 'windwall_dryden_comp'  : Staggered Wind-Wall + MIL-F-8785C Dryden turbulence + updraft
%     6 / 'inverted_upset_wall'   : Project #230 168-deg/80-deg gimbal-lock drop in Staggered Wind-Wall
%     7 / 'agile_fig8_vortex'     : Agile 3D Figure-8 traversing Staggered Shear-Vortex Corridor
%     8 / 'genai_redteam_attack'  : Dynamic GenAI Red-Team synthesized Wind-Wall attack schedule

    arguments
        scenario_id
        seed (1,1) double = 42
        red_attack struct = struct()
    end

    names = { ...
        'sync_windwall_step', ...
        'staggered_fast_front', ...
        'staggered_pulse_brake', ...
        'shear_vortex_donut', ...
        'windwall_dryden_comp', ...
        'inverted_upset_wall', ...
        'agile_fig8_vortex', ...
        'genai_redteam_attack'};

    if isnumeric(scenario_id)
        idx = scenario_id;
        key = names{idx};
    else
        key = char(scenario_id);
        idx = find(strcmpi(names, key), 1);
        if isempty(idx)
            error('Unknown scenario_id: %s', key);
        end
    end

    % Default hover template
    sc.id = idx;
    sc.key = key;
    sc.seed = seed;
    sc.duration = 8.0;
    sc.ts_sim = 1/240;
    sc.ts_ctrl = 1/120;
    sc.ts_wall = 1/120;
    sc.ref_mode = 1;
    sc.target_pos = [0.0; 0.0; 1.15];
    sc.target_yaw = 0.0;
    sc.init_pos = [0.0; 0.0; 1.15];
    sc.init_vel = [0.0; 0.0; 0.0];
    sc.init_rpy = [0.0; 0.0; 0.0];
    sc.init_omega = [0.0; 0.0; 0.0];
    sc.is_upset = false;
    sc.eval_start_time = 0.0;

    % Default Programmable Wind-Wall parameters
    sc.wall_mode = idx;       % 1..8
    sc.supercell_id = 3;      % 1=1x1, 2=1x2, 3=2x2, 4=2x3, 5=2x4
    sc.base_duty = 0.16;      % Background breeze (~2.2 m/s)
    sc.peak_duty = 0.56;      % Peak gust (~7.0 m/s)
    sc.overdrive_gain = 2.5;  % Overdrive authority multiplier
    sc.stagger_dt = 0.040;    % Inter-partition stagger interval [s]
    sc.t_trigger = 1.4;       % Gust trigger time [s]
    sc.pulse_width = 1.8;     % Pulse duration for pulse/brake modes [s]
    sc.shear_gain = 0.35;     % Vertical spatial shear factor
    sc.vortex_gain = 0.0;     % Annular vortex donut weight
    sc.lateral_gain = 0.18;   % Cross-axis swirl/lateral component ratio
    sc.updraft_gain = 0.08;   % Vertical updraft/downdraft ratio
    sc.mod_freq_hz = 0.65;    % Dynamic modulation frequency [Hz]
    sc.burst_amp = 0.0;       % Secondary lateral/updraft 1-cos burst [m/s]

    % Dryden turbulence defaults
    sc.dryden_enable = 0.0;
    sc.dryden_sigma = [0.0; 0.0; 0.0];
    sc.dryden_altitude = 1.8;
    sc.dryden_airspeed = 2.5;
    sc.dryden_spatial_shear = 0.25;

    switch idx
        case 1
            sc.title = 'W1: Synchronous Wind-Wall Step (1x1 Baseline)';
            sc.short_title = 'Sync Wall';
            sc.supercell_id = 1;
            sc.base_duty = 0.15;
            sc.peak_duty = 0.52;
            sc.overdrive_gain = 1.0;
            sc.stagger_dt = 0.0;
            sc.shear_gain = 0.25;
            sc.lateral_gain = 0.12;

        case 2
            sc.title = 'W2: Staggered Fast-Front Wind-Wall (2x2 Overdrive)';
            sc.short_title = 'Stag. Fast-Front';
            sc.supercell_id = 3; % 2x2
            sc.base_duty = 0.15;
            sc.peak_duty = 0.58;
            sc.overdrive_gain = 2.55;
            sc.stagger_dt = 0.042;
            sc.shear_gain = 0.32;
            sc.lateral_gain = 0.22;

        case 3
            sc.title = 'W3: Staggered Pulse + Active Braking (2x4 Supercell)';
            sc.short_title = 'Stag. Pulse+Brake';
            sc.supercell_id = 5; % 2x4
            sc.base_duty = 0.14;
            sc.peak_duty = 0.62;
            sc.overdrive_gain = 2.65;
            sc.stagger_dt = 0.025;
            sc.t_trigger = 1.5;
            sc.pulse_width = 1.6;
            sc.shear_gain = 0.28;
            sc.lateral_gain = -0.20;
            sc.updraft_gain = 0.12;

        case 4
            sc.title = 'W4: Annular Shear-Vortex Donut Wind-Wall';
            sc.short_title = 'Shear-Vortex';
            sc.supercell_id = 4; % 2x3
            sc.base_duty = 0.18;
            sc.peak_duty = 0.64;
            sc.overdrive_gain = 2.2;
            sc.stagger_dt = 0.035;
            sc.t_trigger = 1.0;
            sc.shear_gain = 0.55;
            sc.vortex_gain = 0.70;
            sc.lateral_gain = 0.28;
            sc.updraft_gain = 0.16;
            sc.mod_freq_hz = 0.55;

        case 5
            sc.title = 'W5: Composite Staggered Wind-Wall + Dryden + Updraft';
            sc.short_title = 'Wall+Dryden';
            sc.supercell_id = 3; % 2x2
            sc.base_duty = 0.18;
            sc.peak_duty = 0.54;
            sc.overdrive_gain = 2.4;
            sc.stagger_dt = 0.040;
            sc.t_trigger = 1.2;
            sc.shear_gain = 0.35;
            sc.lateral_gain = 0.16;
            sc.burst_amp = 2.2;
            sc.dryden_enable = 1.0;
            sc.dryden_sigma = [1.1; 0.85; 0.45];
            sc.dryden_altitude = 1.6;
            sc.dryden_airspeed = 2.2;
            sc.seed = seed + 7;

        case 6
            sc.title = 'W6: 168-deg Inverted Gimbal-Lock Drop in Staggered Wind-Wall';
            sc.short_title = 'Inverted+Wall';
            sc.duration = 6.0;
            sc.supercell_id = 3; % 2x2
            sc.base_duty = 0.28; % 3.7 m/s ambient crosswind wall
            sc.peak_duty = 0.56; % escalates into staggered 7.0 m/s gust during recovery
            sc.overdrive_gain = 2.4;
            sc.stagger_dt = 0.038;
            sc.t_trigger = 1.8;
            sc.shear_gain = 0.30;
            sc.lateral_gain = -0.20;
            sc.target_pos = [0.0; 0.0; 1.20];
            sc.init_pos = [0.0; 0.0; 1.65];
            sc.init_vel = [0.7; -0.6; -1.55];
            sc.init_rpy = [deg2rad(168.0); deg2rad(80.0); deg2rad(15.0)];
            sc.init_omega = [-5.5; 4.5; -2.5];
            sc.is_upset = true;
            sc.eval_start_time = 2.0;

        case 7
            sc.title = 'W7: Agile 3D Figure-8 in Staggered Shear-Vortex Corridor';
            sc.short_title = 'Agile Fig-8';
            sc.duration = 10.0;
            sc.ref_mode = 2;
            sc.supercell_id = 3; % 2x2
            sc.base_duty = 0.22;
            sc.peak_duty = 0.58;
            sc.overdrive_gain = 2.35;
            sc.stagger_dt = 0.040;
            sc.t_trigger = 2.2;
            sc.pulse_width = 3.2;
            sc.shear_gain = 0.40;
            sc.vortex_gain = 0.50;
            sc.lateral_gain = -0.22;
            sc.updraft_gain = 0.12;
            sc.target_pos = [0.0; 0.0; 1.15];
            sc.init_pos = [0.0; 0.0; 1.15];
            sc.init_vel = [0.60; 0.72; 0.144];
            sc.dryden_enable = 1.0;
            sc.dryden_sigma = [0.75; 0.60; 0.30];
            sc.dryden_altitude = 1.5;
            sc.dryden_airspeed = 2.5;
            sc.seed = seed + 19;

        case 8
            sc.title = 'W8: GenAI Red-Team Adversarial Wind-Wall Attack';
            sc.short_title = 'Red-Team Attack';
            sc.wall_mode = 2; % Default sub-mode: staggered fast front
            sc.supercell_id = 5;
            sc.base_duty = 0.20;
            sc.peak_duty = 0.68;
            sc.overdrive_gain = 2.8;
            sc.stagger_dt = 0.028;
            sc.t_trigger = 1.3;
            sc.pulse_width = 2.0;
            sc.shear_gain = 0.50;
            sc.vortex_gain = 0.45;
            sc.lateral_gain = 0.26;
            sc.updraft_gain = 0.14;
            sc.mod_freq_hz = 0.75;
            sc.burst_amp = 1.8;
            sc.dryden_enable = 1.0;
            sc.dryden_sigma = [0.9; 0.7; 0.35];
            % Apply custom GenAI Red-Team attack struct fields
            if ~isempty(fieldnames(red_attack))
                if isfield(red_attack, 'title'), sc.title = red_attack.title; end
                if isfield(red_attack, 'wall_mode'), sc.wall_mode = red_attack.wall_mode; end
                if isfield(red_attack, 'supercell_id'), sc.supercell_id = red_attack.supercell_id; end
                if isfield(red_attack, 'base_duty'), sc.base_duty = red_attack.base_duty; end
                if isfield(red_attack, 'peak_duty'), sc.peak_duty = red_attack.peak_duty; end
                if isfield(red_attack, 'overdrive_gain'), sc.overdrive_gain = red_attack.overdrive_gain; end
                if isfield(red_attack, 'stagger_dt'), sc.stagger_dt = red_attack.stagger_dt; end
                if isfield(red_attack, 't_trigger'), sc.t_trigger = red_attack.t_trigger; end
                if isfield(red_attack, 'pulse_width'), sc.pulse_width = red_attack.pulse_width; end
                if isfield(red_attack, 'shear_gain'), sc.shear_gain = red_attack.shear_gain; end
                if isfield(red_attack, 'vortex_gain'), sc.vortex_gain = red_attack.vortex_gain; end
                if isfield(red_attack, 'lateral_gain'), sc.lateral_gain = red_attack.lateral_gain; end
                if isfield(red_attack, 'updraft_gain'), sc.updraft_gain = red_attack.updraft_gain; end
                if isfield(red_attack, 'mod_freq_hz'), sc.mod_freq_hz = red_attack.mod_freq_hz; end
                if isfield(red_attack, 'burst_amp'), sc.burst_amp = red_attack.burst_amp; end
                if isfield(red_attack, 'dryden_sigma')
                    sc.dryden_sigma = red_attack.dryden_sigma(:);
                    sc.dryden_enable = double(any(sc.dryden_sigma > 0));
                end
                if isfield(red_attack, 'ref_mode'), sc.ref_mode = red_attack.ref_mode; end
                if isfield(red_attack, 'duration'), sc.duration = red_attack.duration; end
                if isfield(red_attack, 'is_upset') && red_attack.is_upset
                    sc.is_upset = true;
                    sc.duration = 6.0;
                    sc.eval_start_time = 2.0;
                    sc.target_pos = [0.0; 0.0; 1.20];
                    sc.init_pos = [0.0; 0.0; 1.65];
                    sc.init_vel = [0.7; -0.6; -1.55];
                    roll_d = 168.0; pitch_d = 80.0;
                    if isfield(red_attack, 'init_roll_deg'), roll_d = red_attack.init_roll_deg; end
                    if isfield(red_attack, 'init_pitch_deg'), pitch_d = red_attack.init_pitch_deg; end
                    sc.init_rpy = [deg2rad(roll_d); deg2rad(pitch_d); deg2rad(15.0)];
                    sc.init_omega = [-5.5; 4.5; -2.5];
                elseif sc.ref_mode == 2
                    sc.duration = 10.0;
                    sc.target_pos = [0.0; 0.0; 1.15];
                    sc.init_pos = [0.0; 0.0; 1.15];
                    sc.init_vel = [0.60; 0.72; 0.144];
                end
            end
    end

    sc.init_quat = euler_xyz_to_quat(sc.init_rpy);
end
