function C = coriolis(x, inertia_tensor)
    % x - [roll rad, pitch rad, yaw rad, roll dot rad/s, pitch dot rad/s,
    % yaw dot rad/s] - 6
    I = inertia_tensor;
    Ixx = I(1,1);
    Iyy = I(2,2);
    Izz = I(3,3);

    rpy = x(1:3, 1);
    rpy_dot = x(4:6, 1);
    
    phi = rpy(1, 1);
    theta = rpy(2, 1);
    psi = rpy(3, 1);
    
    phi_dot = rpy_dot(1, 1);
    theta_dot = rpy_dot(2, 1);
    psi_dot = rpy_dot(3, 1);

    C = zeros(3,3);
    C(1,2) = (Iyy - Izz)*(theta_dot*cos(phi)*sin(phi) + psi_dot*sin(phi)^2 * cos(theta)) + (Izz - Iyy)*psi_dot*cos(phi)^2*cos(theta) - Ixx*psi_dot*cos(theta);
    C(1,3) = (Izz - Iyy)*psi_dot*cos(phi)*sin(phi)*cos(theta)^2;
    C(2,1) = -C(1,2);
    C(2,2) = (Izz - Iyy)*phi_dot*cos(phi)*sin(phi);
    C(2,3) = -Ixx*psi_dot*sin(theta)*cos(theta) + Iyy*psi_dot*sin(phi)^2*cos(theta)*sin(theta) + Izz*psi_dot*cos(phi)^2*sin(theta)*cos(theta);
    C(3,1) = (Iyy - Izz)*psi_dot*cos(theta)^2*sin(phi)*cos(phi) - Ixx*theta_dot*cos(theta);
    C(3,2) = (Izz - Iyy)*(theta_dot*cos(phi)*sin(phi)*sin(theta) + phi_dot*sin(phi)^2*cos(theta)) + (Iyy - Izz)*phi_dot*cos(phi)^2*cos(theta) + Ixx*psi_dot*sin(theta)*cos(theta) - Iyy*psi_dot*sin(phi)^2*sin(theta)*cos(theta) - Izz*psi_dot*cos(phi)^2*sin(theta)*cos(theta);
    C(3,3) = (Iyy - Izz)*phi_dot*cos(phi)*sin(phi)*cos(theta)^2 - Iyy*theta_dot*sin(phi)^2*cos(theta)*sin(theta) - Izz*theta_dot*cos(phi)^2*cos(theta)*sin(theta) + Ixx*theta_dot*cos(theta)*sin(theta);
end
