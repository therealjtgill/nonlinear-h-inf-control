function [kp, ki, kd] = h_inf_pid_gains(w1, w2, w3, wu, rpy, rpy_dot, inertia_tensor)
    roll_rad, pitch_rad, yaw_rad = rpy;
    M = inertia(inertia_tensor, roll_rad, pitch_rad, yaw_rad);
    C = coriolis([rpy; rpy_dot], inertia_tensor);

    kp = (w3/w1)*eye(3) + (sqrt(w2^2 + 2*w1*w3)/w1)*inv(M)*(C + eye(3)/(wu^2));
    ki = (w3/w1)*inv(M)*(C + eye/(wu^2));
    kd = (sqrt(w2^2 + 2*w1*w3)/w1) * eye(3) + inv(M)*(C + eye(3)/(wu^2));
end
