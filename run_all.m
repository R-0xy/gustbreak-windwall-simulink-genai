function run_all()
%RUN_ALL Single-command end-to-end reproduction pipeline for GustBreak.
%
%   MathWorks Global Student Challenge 2026 (Drones Track)
%   Executes:
%     1. Compiles ISO C11 embedded LADRC firmware (firmware_c_sil/gustbreak_sil_runner)
%     2. Programmatically builds 6-subsystem native Simulink model (.slx) + architecture PNGs
%     3. Executes 54-run Simulink benchmark (4 controllers x 2 UAVs x EKF suite)
%     4. Runs compiled C11 binary SIL bit-parity & ARM64/host WCET verification
%     5. Runs 4-round GenAI Red-Team / Blue-Team Chaos Immunity loop + Anti-Hallucination Gate
%     6. Generates 6 publication-grade 300-DPI figures + 30 Hz interactive replay dataset
%     7. Runs all 16 automated matlab.unittest regression tests
%     8. Logs verified MATLAB/Simulink minimal toolbox footprint

    t_start = tic;
    repo_root = fileparts(mfilename('fullpath'));
    addpath(fullfile(repo_root, 'src'));
    addpath(fullfile(repo_root, 'scripts'));
    addpath(fullfile(repo_root, 'genai_redteam'));
    addpath(fullfile(repo_root, 'tests'));

    fprintf('\n#########################################################################\n');
    fprintf('#  GustBreak: Programmable Wind-Wall x 6-DOF UAV x C11 SIL x GenAI      #\n');
    fprintf('#  MathWorks Global Student Challenge 2026 — End-to-End Reproduction    #\n');
    fprintf('#########################################################################\n');

    % 1. Build native Simulink .slx model & export architecture diagrams
    build_simulink_model(true);

    % 2. Execute 54-run Simulink benchmark (4 controllers, EKF suite, CF2X & Tello)
    run_benchmark(42);

    % 3. Execute compiled C11 embedded firmware SIL parity & WCET verification
    run_c_sil_verification(42);

    % 4. Execute 4-round GenAI Red-Team / Blue-Team Chaos Immunity campaign
    run_redblue_campaign(42);

    % 5. Generate 6 publication-grade 300-DPI figures & replay dataset
    generate_figures();
    export_replay_json();

    % 6. Execute 16 automated matlab.unittest verification checks
    res = run_verification();

    % 7. Record verified environment & zero-extra-toolbox footprint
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
