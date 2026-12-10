function M = inertia(inertia_tensor, roll_rad, pitch_rad, yaw_rad)
    
    phi = roll_rad;
    theta = pitch_rad;
    psi = yaw_rad;

    I = inertia_tensor;
    Ixx = I(1,1);
    Iyy = I(2,2);
    Izz = I(3,3);
    
    M = zeros(3,3);
    M(1,1) = Ixx;
    M(1,3) = -Ixx * sin(theta);
    M(2,2) = Iyy*cos(phi)^2 + Izz*sin(phi)^2;
    M(2,3) = (Iyy - Izz)*cos(phi)*sin(phi)*cos(theta);
    M(3,1) = M(1,3);
    M(3,2) = M(2,3);
    M(3,3) = Ixx*sin(theta)^2 + Iyy*sin(phi)^2*cos(theta)^2 + Izz*cos(phi)^2 * cos(theta)^2;
end
