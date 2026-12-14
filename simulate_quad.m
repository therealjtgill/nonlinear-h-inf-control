function [xs, us] = simulate_quad(x_init, T, dt, controller_inertia_tensor, ref_trajectory_func, noise_func, disturbance_func, steps_per_sample, actual_inertia_tensor)
    % x_init: [rpy; rpy_dot] rad, rad/s(6 elements)
    % T: end time (s)
    % dt: time between timesteps (s)
    % controller_inertia_tensor: moment of inertia tensor in body frame (3x3 matrix)
    % actual_inertia_tensor
    % ref_trajectory_func: function that takes time as an argument and
    %   returns [x_ref, rpy_ddot_ref]
    %     x_ref: [rpy_ref; rpy_dot_ref] rad, rad/s
    %     rpy_ddot_ref: [rpy_dot_dot_ref] rad/s^2
    % noise_func: function that takes in time and returns noise
    %   that's added to measured states
    % disturbance_func: function that takes in time and returns a [3,1]
    %   disturbance that's applied to the control input
    % steps_per_sample: integer indicating how many simulation steps should
    %   be taken between calculating new controller inputs

    arguments
        x_init (6,1) double
        T double
        dt double
        controller_inertia_tensor (3,3) double
        ref_trajectory_func function_handle
        noise_func function_handle = @(t) zeros(6,1);
        disturbance_func function_handle = @(t) zeros(3,1);
        steps_per_sample uint32 = 1;
        actual_inertia_tensor (3,3) double = controller_inertia_tensor;
    end

    x = x_init;

    w1 = 0.1;
    w2 = 3;
    w3 = 9;
    wu = 1.5;

    error_integral = zeros(3,1);

    xs = [];
    us = [];

    dynamics_func = @(x,u)rpy_dynamics(x, u, actual_inertia_tensor);
    steps = 0;
    u_torque = zeros(3,1);
    for t = 0:dt:T
        [x_ref, rpy_ddot_ref] = ref_trajectory_func(t);

        if (mod(steps, steps_per_sample) == 0)
            u_torque = controller(x + noise_func(t), x_ref, rpy_ddot_ref, error_integral, controller_inertia_tensor, w1, w2, w3, wu);
        end

        error_integral = error_integral + dt * (x(1:3) - x_ref(1:3));

        x = rk4(dynamics_func, x, u_torque + disturbance_func(t), dt);

        xs = [xs x];
        us = [us u_torque];
        steps = steps + 1;
    end
    
end
