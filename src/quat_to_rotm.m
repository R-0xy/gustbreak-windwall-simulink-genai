function R = quat_to_rotm(q)
%QUAT_TO_ROTM Convert Hamilton scalar-first unit quaternion [qw;qx;qy;qz] to R(B->W).
    q = q(:) / max(norm(q), 1e-12);
    qw = q(1); qx = q(2); qy = q(3); qz = q(4);
    R = [1 - 2*(qy^2 + qz^2),     2*(qx*qy - qw*qz),     2*(qx*qz + qw*qy); ...
             2*(qx*qy + qw*qz), 1 - 2*(qx^2 + qz^2),     2*(qy*qz - qw*qx); ...
             2*(qx*qz - qw*qy),     2*(qy*qz + qw*qx), 1 - 2*(qx^2 + qy^2)];
end
