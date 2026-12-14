function [Kp, Ki, Kd] = h_inf_pid_gains(w1, w2, w3, wu, rpy, rpy_dot, inertia_tensor)
    % [roll_rad, pitch_rad, yaw_rad] = rpy;
    roll_rad = rpy(1);
    pitch_rad = rpy(2);
    yaw_rad = rpy(3);
    M = inertia(inertia_tensor, roll_rad, pitch_rad, yaw_rad);
    C = coriolis([rpy; rpy_dot], inertia_tensor);
    M_inv = inv(M);
    Kp = (w3/w1)*eye(3) + (sqrt(w2^2 + 2*w1*w3)/w1)*M_inv*(C + eye(3))/(wu^2);
    Ki = (w3/w1)*M_inv*(C + eye/(wu^2));
    Kd = (sqrt(w2^2 + 2*w1*w3)/w1) * eye(3) + M_inv*(C + eye(3)/(wu^2));
end
