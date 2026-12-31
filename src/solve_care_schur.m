function [P, K, residual] = solve_care_schur(A, B, Q, R)
%SOLVE_CARE_SCHUR Self-contained continuous Algebraic Riccati Equation solver.
%   Uses real ordered Schur decomposition of the 2n x 2n Hamiltonian matrix
%   (Laub's method), requiring ONLY base MATLAB (zero Control System Toolbox).
    n = size(A, 1);
    R_inv_Bt = R \ B';
    G = B * R_inv_Bt;
    H = [A, -G; -Q, -A'];
    [U, T] = schur(H, 'real');
    [U, ~] = ordschur(U, T, 'lhp');
    U11 = U(1:n, 1:n);
    U21 = U(n+1:2*n, 1:n);
    P = U21 / U11;
    P = 0.5 * (P + P');
    K = R_inv_Bt * P;
    R_mat = A' * P + P * A - P * G * P + Q;
    residual = norm(R_mat, 'fro') / max(norm(Q, 'fro'), 1.0);
end
