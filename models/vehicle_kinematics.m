function dpose = vehicle_kinematics(pose, x3)
%VEHICLE_KINEMATICS Global planar pose kinematics [X; Y; psi].
%
%   dpose = vehicle_kinematics(pose, x3)
%
% Inputs:
%   pose = [X; Y; psi]  global position [m] and heading angle [rad] (+CCW from +X)
%   x3   = [vx; vy; r]  body velocities [m/s] and yaw rate [rad/s]
%
% Output:
%   dpose = [dX; dY; dpsi]

psi = pose(3);
vx  = x3(1);
vy  = x3(2);
r   = x3(3);

cp = cos(psi);
sp = sin(psi);

dX   = vx * cp - vy * sp;
dY   = vx * sp + vy * cp;
dpsi = r;

dpose = [dX; dY; dpsi];
end
