function [dx, diag] = vehicle_dynamics(x3, u, params, mu_scale)
%VEHICLE_DYNAMICS 3-DOF nonlinear single-track (bicycle) body dynamics.
%
%   [dx, diag] = vehicle_dynamics(x3, u, params, mu_scale)
%
% State:
%   x3 = [vx; vy; r]   body longitudinal velocity [m/s], lateral velocity [m/s],
%                      yaw rate [rad/s] (ISO right-handed: x forward, y left, z up)
% Input:
%   u  = [delta; Fx_r] front steering angle [rad] (+CCW/left),
%                      rear axle longitudinal drive force command [N]
% Parameters:
%   params   - struct from load_vehicle_params()
%   mu_scale - optional friction multiplier relative to nominal (default: 1.0)
%
% Equations:
%   vxf_t = vx*cos(delta) + (vy + lf*r)*sin(delta)
%   vyf_t = -vx*sin(delta) + (vy + lf*r)*cos(delta)
%   alpha_f = -atan2(vyf_t, vxf_t)
%   alpha_r = -atan2(vy - lr*r, vx)
%   Fx_f_body = -Fy_f*sin(delta),  Fy_f_body = Fy_f*cos(delta)
%   dvx = (Fx_f_body + Fx_r_eff)/m + r*vy
%   dvy = (Fy_f_body + Fy_r)/m - r*vx
%   dr  = (lf*Fy_f_body - lr*Fy_r)/Iz

if nargin < 4 || isempty(mu_scale)
    mu_scale = 1.0;
end

vx = x3(1);
vy = x3(2);
r  = x3(3);

delta    = u(1);
Fx_r_cmd = u(2);

cd = cos(delta);
sd = sin(delta);

% Exact atan2 tire slip angles (no small-angle approximation)
vxf_t =  vx * cd + (vy + params.lf * r) * sd;
vyf_t = -vx * sd + (vy + params.lf * r) * cd;
alpha_f = -atan2(vyf_t, vxf_t);
alpha_r = -atan2(vy - params.lr * r, vx);

% Axle tire forces with plant longitudinal saturation and floor-regularized friction circle
[Fy_f, Fy_r, tire_info] = vehicle_tire_axle(alpha_f, alpha_r, Fx_r_cmd, params, mu_scale);
Fx_r_eff = tire_info.Fx_r_eff;

% Rotate passive front axle lateral force into body frame (Fx_f = 0)
Fx_f_body = -Fy_f * sd;
Fy_f_body =  Fy_f * cd;

% 3-DOF body dynamics
dvx = (Fx_f_body + Fx_r_eff) / params.m + r * vy;
dvy = (Fy_f_body + Fy_r) / params.m - r * vx;
dr  = (params.lf * Fy_f_body - params.lr * Fy_r) / params.Iz;

dx = [dvx; dvy; dr];

if nargout >= 2
    V2 = vx * vx + vy * vy;
    V  = sqrt(V2);
    beta = atan2(vy, vx);
    if V2 > 1e-12
        dbeta = (vx * dvy - vy * dvx) / V2;
    else
        dbeta = 0.0;
    end

    diag = struct();
    diag.alpha_f = alpha_f;
    diag.alpha_r = alpha_r;
    diag.Fy_f = Fy_f;
    diag.Fy_r = Fy_r;
    diag.Fy_r_cap = tire_info.Fy_r_cap;
    diag.Fx_f_body = Fx_f_body;
    diag.Fy_f_body = Fy_f_body;
    diag.Fx_r_cmd = Fx_r_cmd;
    diag.Fx_r_eff = Fx_r_eff;
    diag.Fx_r_saturated_by_plant = tire_info.Fx_r_saturated_by_plant;
    diag.V = V;
    diag.beta = beta;
    diag.dbeta = dbeta;
    diag.mu_scale = mu_scale;
    diag.mu_scale_f = tire_info.mu_scale_f;
    diag.mu_scale_r = tire_info.mu_scale_r;
    diag.mu_f = tire_info.mu_f;
    diag.mu_r = tire_info.mu_r;
    diag.alpha_f_out_of_domain = tire_info.alpha_f_out_of_domain;
    diag.alpha_r_out_of_domain = tire_info.alpha_r_out_of_domain;
end
end
