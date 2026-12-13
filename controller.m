function torque = controller(x, x_ref, rpy_ddot_ref, error_integral, inertia_tensor, w1, w2, w3, wu)
    rpy = x(1:3);
    rpy_dot = x(4:6);
    rpy_ref = x_ref(1:3);
    rpy_dot_ref = x_ref(4:6);
    M = inertia(inertia_tensor, rpy(1), rpy(2), rpy(3));
    C = coriolis(x, inertia_tensor);
    [Kp, Ki, Kd] = h_inf_pid_gains(w1, w2, w3, wu, rpy, rpy_dot, inertia_tensor);
    torque = M * rpy_ddot_ref + C * rpy_dot - M * (Kp * (rpy - rpy_ref) + Kd * (rpy_dot - rpy_dot_ref) + Ki * (error_integral));
end
