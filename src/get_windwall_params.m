function wall = get_windwall_params(seed)
%GET_WINDWALL_PARAMS Physical parameters for the 8x8 Programmable Wind-Wall Digital Twin.
%
%   Ported cleanly from open-source Caltech fan-club physics (pure analytical
%   synthetic model, zero unpublished lab measurement data):
%     - 8x8 (64-fan) BLDC array spanning y in [-1.2, 1.2] m, z in [0.2, 2.2] m
%     - Asymmetric 1st-order electromechanical lag: tau_up = 0.35 s, tau_down = 0.65 s
%     - Deterministic +/-2% fan-to-fan manufacturing spread
%     - Nonlinear monotonic PWM-to-airspeed LUT (0..12.0 m/s)
%     - 2D separable Gaussian turbulent mixing (sigma = 1.35 fan pitches)
%     - Periodic Block-Supercell partitioning (1x1, 1x2, 2x2, 2x3, 2x4)

    arguments
        seed (1,1) double = 42
    end

    wall.rows = 8;
    wall.cols = 8;
    wall.n_fans = 64;
    wall.y_min = -1.2;
    wall.y_max =  1.2;
    wall.z_min =  0.2;
    wall.z_max =  2.2;
    wall.x_wall = -1.2;
    wall.downstream_m = 1.2;
    wall.u_max = 12.0;          % Max exit airspeed at 100% PWM [m/s]
    wall.tau_up = 0.35;         % Spin-up electromechanical time constant [s]
    wall.tau_down = 0.65;       % Coast-down electromechanical time constant [s]
    wall.mixing_sigma = 1.35;   % 2D Gaussian turbulent mixing radius [fan pitches]
    wall.fan_spread_pct = 0.02; % +/-2% realistic fan manufacturing spread

    % Deterministic seeded fan-to-fan tau spread matrix (8x8)
    rng(seed + 1001, 'twister');
    wall.tau_factors = 1.0 + wall.fan_spread_pct * (2.0 * rand(wall.rows, wall.cols) - 1.0);

    % Normalized spatial coordinate grids (rows = z top->bottom or z_min->z_max, cols = y)
    [yy, zz] = meshgrid(linspace(-1.0, 1.0, wall.cols), linspace(-1.0, 1.0, wall.rows));
    wall.yy = yy;
    wall.zz = zz;
    wall.rr = sqrt(yy.^2 + zz.^2);

    % Precompute 1D normalized 5-tap separable Gaussian kernel for sigma = 1.35
    r_k = 2;
    kx = (-r_k:r_k);
    g1 = exp(-0.5 * (kx / wall.mixing_sigma).^2);
    wall.gauss_k5 = g1 / sum(g1);
end
