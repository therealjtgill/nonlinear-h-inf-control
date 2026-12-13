function [x_ref, rpy_ddot_ref] = ref_traj(t)
    A = [0.3; 0.4; 0.5];
    w = [1; 2; 3];
    
    rpy = A .* sin(w*t);
    rpy_dot = A .* w .* cos(w*t);
    rpy_ddot_ref = -A .* w.^2 .* sin(w*t);
    
    x_ref = [rpy; rpy_dot];
end
