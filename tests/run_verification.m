function res = run_verification()
%RUN_VERIFICATION Execute all 16 automated GustBreak matlab.unittest checks.
    tests_dir = fileparts(mfilename('fullpath'));
    repo_root = fileparts(tests_dir);
    addpath(fullfile(repo_root, 'src'));
    addpath(fullfile(repo_root, 'scripts'));
    addpath(fullfile(repo_root, 'genai_redteam'));

    fprintf('\n===========================================================================\n');
    fprintf('  Running 16 Automated GustBreak Simulink / C11-SIL / EKF / GenAI Tests\n');
    fprintf('===========================================================================\n');
    res = runtests(fullfile(tests_dir, 'GustBreakVerificationTest.m'));
    disp(table(res));

    n_pass = sum([res.Passed]);
    n_tot  = numel(res);
    fprintf('Verification Summary: %d / %d PASSED.\n', n_pass, n_tot);
    if n_pass ~= n_tot
        error('Verification suite failed (%d/%d passed).', n_pass, n_tot);
    end
end
