%% Rotate from body frame to world frame (FRD to NED matrix from RPY in radians)
function R = R_B_to_W(roll_rad, pitch_rad, yaw_rad)
    sphi = sin(roll_rad);
    cphi = cos(roll_rad);
    stheta = sin(pitch_rad);
    ctheta = cos(pitch_rad);
    spsi = sin(yaw_rad);
    cpsi = cos(yaw_rad);
    R = [
        [cpsi * ctheta     cpsi * stheta * sphi - spsi * cphi   cpsi*stheta*cphi + spsi*sphi];
        [spsi*ctheta       spsi*stheta*sphi + cpsi*cphi         spsi*stheta*cphi - cpsi*stheta];
        [-stheta           ctheta*sphi                          ctheta*cphi]
    ];
end
