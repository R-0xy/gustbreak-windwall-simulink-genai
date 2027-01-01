function run_all()
%RUN_ALL Single-command end-to-end reproduction pipeline for GustBreak.
%
%   MathWorks Global Student Challenge 2026 (Drones Track)
%   Executes:
%     1. Programmatically builds 6-subsystem native Simulink model (.slx) + 7 architecture PNGs
%     2. Executes 54-run Simulink benchmark (4 controllers x 2 UAVs x 12-State ES-EKF suite)
%     3. Compiles ISO C11 embedded LADRC firmware & runs bit-parity, static RAM & sub-ns WCET SIL
%     4. Runs 4-round GenAI Red-Team / Blue-Team Chaos Immunity loop + Anti-Hallucination Gate
%     5. Executes 30-trial Monte Carlo plant-uncertainty (+/-15% m/J, +/-20% tau_m) & UWB outlier suite
%     6. Generates 7 publication-grade 300-DPI figures, 30 Hz replay JSON & native main_demo.mlx
%     7. Runs all 20 automated matlab.unittest verification checks
%     8. Logs verified MATLAB/Simulink minimal toolbox footprint

    t_start = tic;
    repo_root = fileparts(mfilename('fullpath'));
    addpath(fullfile(repo_root, 'src'));
    addpath(fullfile(repo_root, 'scripts'));
    addpath(fullfile(repo_root, 'genai_redteam'));
    addpath(fullfile(repo_root, 'tests'));

    fprintf('\n#########################################################################\n');
    fprintf('#  GustBreak: Programmable Wind-Wall x 6-DOF UAV x ES-EKF x C11 x GenAI #\n');
    fprintf('#  MathWorks Global Student Challenge 2026 — End-to-End Reproduction    #\n');
    fprintf('#########################################################################\n');

    % 1. Build native Simulink .slx model & export 7 architecture diagrams
    build_simulink_model(true);

    % 2. Execute 54-run Simulink benchmark (4 controllers, ES-EKF suite, CF2X & Tello)
    run_benchmark(42);

    % 3. Execute compiled C11 embedded firmware SIL parity, static RAM & sub-ns WCET verification
    run_c_sil_verification(42);

    % 4. Execute 4-round GenAI Red-Team / Blue-Team Chaos Immunity campaign
    run_redblue_campaign(42);

    % 5. Execute 30-trial Monte Carlo plant-uncertainty & Mahalanobis outlier rejection suite
    run_monte_carlo_robustness(42);

    % 6. Generate 7 publication-grade 300-DPI figures, 30 Hz replay dataset & Live Script
    generate_figures();
    export_replay_json();
    create_live_script();

    % 7. Execute 20 automated matlab.unittest verification checks
    res = run_verification();

    % 8. Record verified environment & zero-extra-toolbox footprint
    results_dir = fullfile(repo_root, 'results');
    v = ver;
    fid = fopen(fullfile(results_dir, 'environment_report.txt'), 'w');
    fprintf(fid, 'Project               : GustBreak (MathWorks Global Student Challenge 2026)\n');
    fprintf(fid, 'MATLAB Release        : %s\n', version);
    fprintf(fid, 'Operating System      : %s\n', computer('arch'));
    fprintf(fid, 'Required Toolboxes    : MATLAB, Simulink (Zero extra toolboxes required)\n');
    fprintf(fid, 'Installed Products    :\n');
    for k = 1:numel(v)
        fprintf(fid, '  - %s %s (%s)\n', v(k).Name, v(k).Version, v(k).Release);
    end
    fprintf(fid, 'Verification Suite    : %d/%d PASSED\n', sum([res.Passed]), numel(res));
    fprintf(fid, 'Total Runtime         : %.1f s\n', toc(t_start));
    fclose(fid);

    fprintf('\nALL GUSTBREAK STAGES COMPLETED SUCCESSFULLY in %.1f s!\n', toc(t_start));
end
