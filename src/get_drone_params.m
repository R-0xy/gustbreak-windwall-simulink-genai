function params = get_drone_params(model_name)
%GET_DRONE_PARAMS Physical & aerodynamic parameters for public micro-UAVs.
%
%   params = get_drone_params('cf2x')   % Crazyflie 2.x (27 g X-frame)
%   params = get_drone_params('tello')  % Micro-UAV 87 g X-frame (Tello class)
%
%   All parameters follow strict SI units (m, kg, s, N, N*m, rad, RPM).
%   Frames: ENU World (+Z up), FLU Body (+z thrust), Hamilton quat [qw;qx;qy;qz].

    arguments
        model_name (1,:) char {mustBeMember(model_name, {'cf2x', 'tello'})} = 'cf2x'
    end

    g = 9.80665;
    rho = 1.225;

    switch lower(model_name)
        case 'cf2x'
            params.name = 'Crazyflie 2.x (CF2X)';
            params.model_id = 'cf2x';
            params.m = 0.027;
            params.arm = 0.0397;
            params.Ixx = 1.40e-5;
            params.Iyy = 1.40e-5;
            params.Izz = 2.17e-5;
            params.kf = 3.16e-10;
            params.km = 7.94e-12;
            params.t2w = 2.25;
            params.prop_radius = 2.31348e-2;
            params.drag_coeff = [9.1785e-7; 9.1785e-7; 10.311e-7];
            params.motor_tau = 0.015;

        case 'tello'
            params.name = 'Micro-UAV 87g (Tello Class)';
            params.model_id = 'tello';
            params.m = 0.087;
            params.arm = 0.0674;
            params.Ixx = 7.42e-5;
            params.Iyy = 8.18e-5;
            params.Izz = 1.32e-4;
            params.kf = 1.02e-9;
            params.km = 2.55e-11;
            params.t2w = 2.10;
            params.prop_radius = 3.81e-2;
            params.drag_coeff = [1.65e-6; 1.65e-6; 1.95e-6];
            params.motor_tau = 0.022;
    end

    params.g = g;
    params.rho = rho;
    params.weight = params.m * g;
    params.J = diag([params.Ixx, params.Iyy, params.Izz]);
    params.J_inv = diag([1/params.Ixx, 1/params.Iyy, 1/params.Izz]);

    params.max_thrust = params.t2w * params.weight;
    params.max_rpm_sq = params.max_thrust / (4.0 * params.kf);
    params.max_rpm = sqrt(params.max_rpm_sq);
    params.hover_rpm = sqrt(params.weight / (4.0 * params.kf));

    c_xy = params.arm * params.kf / sqrt(2.0);
    params.alloc_matrix = [ ...
         params.kf,  params.kf,  params.kf,  params.kf; ...
        -c_xy,      -c_xy,       c_xy,       c_xy; ...
        -c_xy,       c_xy,       c_xy,      -c_xy; ...
        -params.km,  params.km, -params.km,  params.km];
    params.alloc_inv = inv(params.alloc_matrix);

    cf2_arm = 0.0397;
    area_scale = (params.arm / cf2_arm)^2;
    params.body_drag_area = [0.0025; 0.0025; 0.0065] * area_scale;
    params.cp_offset_body = [0.0; 0.0; 0.20 * params.arm];
    params.gust_torque_scale = 1.0;

    params.min_safe_z = 0.05;
    params.flip_angle_deg = 85;
end
