function simulate_quad(x_init, T, dt, inertia_tensor, ref_trajectory_func, noise_func, disturbance_func)
    % x_init: [rpy; rpy_dot] rad, rad/s(6 elements)
    % T: end time (s)
    % dt: time between timesteps (s)
    % inertia_tensor: moment of inertia tensor in body frame (3x3 matrix)
    % ref_trajectory_func: function that takes time as an argument and
    %   returns [x_ref, rpy_ddot_ref]
    %     x_ref: [rpy_ref; rpy_dot_ref] rad, rad/s
    %     rpy_ddot_ref: [rpy_dot_dot_ref] rad/s^2
    % noise_func: function that takes in time and returns noise
    % that's added to measured states
    % disturbance_func: function that takes in time and returns a
    % disturbance that's applied to the control input

    arguments
        x_init (6,1) double
        T double
        dt double
        inertia_tensor (3,3) double
        ref_trajectory_func function_handle
        noise_func function_handle = @(t) zeros(6,1);
        disturbance_func function_handle = @(t) zeros(3,1);
    end

    x = x_init;

    w1 = 0.1;
    w2 = 3;
    w3 = 9;
    wu = 1.5;

    error_integral = zeros(3,1);

    xs = [x];
    us = [];

    dynamics_func = @(x,u)rpy_dynamics(x, u, inertia_tensor);
    for t = 1:dt:T
        [x_ref, rpy_ddot_ref] = ref_trajectory_func(t);

        u_torque = controller(x + noise_func(t), x_ref, rpy_ddot_ref, error_integral, inertia_tensor, w1, w2, w3, wu);

        error_integral = error_integral + dt * (x(1:3) - x_ref(1:3));

        x = rk4(dynamics_func, x, u_torque + disturbance_func(t), dt);

        xs = [xs x];
        us = [us u_torque];
    end

    size(xs)
    size(1:dt:T)
    plot(1:dt:T, xs(1,2:end)); hold on;
    plot(1:dt:T, xs(2,2:end)); hold on;
    plot(1:dt:T, xs(3,2:end));

    figure; hold off;
    plot(1:dt:T, us(1,:)); hold on;
    plot(1:dt:T, us(2,:)); hold on;
    plot(1:dt:T, us(3,:));
end
