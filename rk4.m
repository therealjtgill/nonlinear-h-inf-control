function x_next = rk4(dynamics_func, x, u, dt)
    k1 = dynamics_func(x, u);
    k2 = dynamics_func(x + k1*dt/2, u);
    k3 = dynamics_func(x + k2*dt/2, u);
    k4 = dynamics_func(x + k3*dt, u);
    x_next = x + (dt/6) * (k1 + 2*k2 + 2*k3 + k4);
end
