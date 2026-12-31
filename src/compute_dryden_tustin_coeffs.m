function dryden = compute_dryden_tustin_coeffs(sigma, altitude, airspeed, dt, duration, seed)
%COMPUTE_DRYDEN_TUSTIN_COEFFS Exact Tustin MIL-F-8785C Dryden filter & white noise.
    arguments
        sigma (3,1) double
        altitude (1,1) double {mustBePositive}
        airspeed (1,1) double {mustBePositive}
        dt (1,1) double {mustBePositive}
        duration (1,1) double {mustBePositive}
        seed (1,1) double = 42
    end

    h_eff = max(altitude, 0.5);
    V_eff = max(airspeed, 0.2);
    lz_ft = 3.28084 * h_eff;
    lx_ft = lz_ft / ((0.177 + 0.000823 * lz_ft)^1.2);
    L = [lx_ft; lx_ft; lz_ft] / 3.28084;

    dryden.length_scales = L;
    dryden.sigma = sigma(:);
    dryden.dt = dt;
    dryden.num = zeros(3, 3);
    dryden.den = zeros(3, 3);

    inv_dt = 1.0 / dt;
    inv_dt2 = inv_dt * inv_dt;

    for i = 1:3
        if sigma(i) <= 0
            dryden.num(i, :) = [0, 0, 0];
            dryden.den(i, :) = [1, 0, 0];
        else
            tau = 2.0 * L(i) / V_eff;
            b = sqrt(3.0) * tau;
            c = tau;
            alpha = sigma(i) * sqrt(tau);
            beta = alpha * b;
            delta = 2.0 * c;
            gamma = c * c;

            c1 = 1.0 + 2.0 * delta * inv_dt + 4.0 * gamma * inv_dt2;
            c2 = 2.0 - 8.0 * gamma * inv_dt2;
            c3 = 1.0 - 2.0 * delta * inv_dt + 4.0 * gamma * inv_dt2;
            c4 = alpha + 2.0 * beta * inv_dt;
            c5 = 2.0 * alpha;
            c6 = alpha - 2.0 * beta * inv_dt;

            dryden.num(i, :) = [c4, c5, c6] / c1;
            dryden.den(i, :) = [1.0, c2 / c1, c3 / c1];
        end
    end

    n_steps = ceil(duration / dt) + 5;
    t_vec = (0:n_steps-1)' * dt;
    rng(seed, 'twister');
    u_white = randn(n_steps, 3) / sqrt(dt);
    dryden.noise_matrix = [t_vec, u_white];

    turb = zeros(n_steps, 3);
    for i = 1:3
        if sigma(i) > 0
            turb(:, i) = filter(dryden.num(i, :), dryden.den(i, :), u_white(:, i));
        end
    end
    dryden.turb_ref = turb;
    dryden.t_vec = t_vec;
end
