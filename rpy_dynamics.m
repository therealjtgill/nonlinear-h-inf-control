% x1 = rpy
% x2 = rpy_dot

% x1_dot = x2
% x2_dot = M(x1)^(-1)*(tau_x1 - C(x1, x2) * x2)

function x_dot = rpy_dynamics(x, torque, inertia_tensor)
    x_dot = zeros(6,1);

    rpy_dot = x(4:6, 1);

    M = inertia(inertia_tensor, x(1), x(2), x(3));

    C = coriolis(x, inertia_tensor);

    x_dot(1:3, 1) = rpy_dot;
    x_dot(4:6, 1) = M\(torque - C*rpy_dot);
end
