function q = euler_xyz_to_quat(rpy)
%EULER_XYZ_TO_QUAT Convert ZYX Euler angles [roll; pitch; yaw] (rad) to Hamilton quat.
    phi = rpy(1); theta = rpy(2); psi = rpy(3);
    cr = cos(0.5*phi);   sr = sin(0.5*phi);
    cp = cos(0.5*theta); sp = sin(0.5*theta);
    cy = cos(0.5*psi);   sy = sin(0.5*psi);
    q = [cr*cp*cy + sr*sp*sy; ...
         sr*cp*cy - cr*sp*sy; ...
         cr*sp*cy + sr*cp*sy; ...
         cr*cp*sy - sr*sp*cy];
    q = q / max(norm(q), 1e-12);
end
