function [sim_out, metrics, cfg] = run_single_sim(drone_name, scenario_id, ctrl_mode, seed, overrides, red_attack)
%RUN_SINGLE_SIM Execute one closed-loop Simulink simulation of gustbreak_windwall_sil.slx.
    arguments
        drone_name (1,:) char = 'cf2x'
        scenario_id = 2
        ctrl_mode (1,1) double = 3
        seed (1,1) double = 42
        overrides struct = struct()
        red_attack struct = struct()
    end

    model_name = 'gustbreak_windwall_sil';
    if ~bdIsLoaded(model_name)
        repo_root = fileparts(fileparts(mfilename('fullpath')));
        model_path = fullfile(repo_root, 'models', [model_name '.slx']);
        if ~isfile(model_path)
            error('Simulink model not found: %s. Run scripts/build_simulink_model first.', model_path);
        end
        load_system(model_path);
    end

    [cfg, dryden_noise_in, sensor_noise_in] = create_sim_config( ...
        drone_name, scenario_id, ctrl_mode, seed, overrides, red_attack);

    sim_in = Simulink.SimulationInput(model_name);
    sim_in = sim_in.setVariable('cfg', cfg);
    sim_in = sim_in.setVariable('dryden_noise_in', dryden_noise_in);
    sim_in = sim_in.setVariable('sensor_noise_in', sensor_noise_in);

    sim_out = sim(sim_in);
    metrics = compute_flight_metrics(sim_out, cfg);
end
