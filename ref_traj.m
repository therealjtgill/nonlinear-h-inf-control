function [x_ref, rpy_ddot_ref] = ref_traj(t)
    a = [0.3; 0.4; 0.5];
    w = [1; 2; 3];
    
    rpy = a .* sin(w*t);
    rpy_dot = a .* w .* cos(w*t);
    rpy_ddot_ref = -a .* w.^2 .* sin(w*t);
    
    x_ref = [rpy; rpy_dot];
end
