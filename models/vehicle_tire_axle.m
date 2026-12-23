function [Fy_f, Fy_r, info] = vehicle_tire_axle(alpha_f, alpha_r, Fx_r_cmd, params, mu_scale)
%VEHICLE_TIRE_AXLE Front and rear axle lateral forces with floor-regularized friction circle.
%
%   [Fy_f, Fy_r, info] = vehicle_tire_axle(alpha_f, alpha_r, Fx_r_cmd, params, mu_scale)
%
% Uses frozen Option B front/rear 4-coefficient Pacejka parameters with:
%   1) Zero load extrapolation at nominal mu_scale = 1.0:
%      D_f = mu_f * Fz_f = 2 * D_wf,  q_r = mu_r * Fz_r = 2 * D_wr.
%   2) Smooth analytical extension beyond the official MF52 domain
%      (|alpha| > 0.3239 rad = 18.5581 deg) without throwing errors, while
%      reporting out-of-domain flags/counts/ratios in info.
%   3) Plant longitudinal force saturation:
%      Fx_r_eff = min(max(Fx_r_cmd, 0), mu_r * Fz_r)
%      so the smooth rear friction circle remains well-defined when
%      mu_scale < 1 and identical across MATLAB, Simulink, and PyTorch.
%   4) Smooth rear lateral capacity:
%      Fy_r_cap = sqrt(max((mu_r * Fz_r)^2 - Fx_r_eff^2, (eps_F_ratio * mu_r * Fz_r)^2))
%
% Inputs:
%   alpha_f   - Front slip angle [rad] (scalar or array)
%   alpha_r   - Rear slip angle [rad] (same size as alpha_f)
%   Fx_r_cmd  - Commanded rear axle longitudinal force [N] (scalar or matching size)
%   params    - Struct from load_vehicle_params()
%   mu_scale  - Optional road friction multiplier (default: 1.0, must be > 0).
%               Supports scalar/array (applied to both axles), 2-element
%               vector [mu_scale_f, mu_scale_r] for scalar alpha_f/alpha_r,
%               or struct('front', ms_f, 'rear', ms_r) for per-axle drops (Exp 6C).

if nargin < 5 || isempty(mu_scale)
    mu_scale = 1.0;
end

if isstruct(mu_scale)
    mu_scale_f = mu_scale.front;
    mu_scale_r = mu_scale.rear;
elseif isscalar(alpha_f) && numel(mu_scale) == 2
    mu_scale_f = mu_scale(1);
    mu_scale_r = mu_scale(2);
else
    mu_scale_f = mu_scale;
    mu_scale_r = mu_scale;
end

mu_f = mu_scale_f .* params.front.mu_nom;
mu_r = mu_scale_r .* params.rear.mu_nom;

D_f = mu_f .* params.Fz_f;
q_r = mu_r .* params.Fz_r;

% Physical longitudinal force saturation on the rear axle
Fx_r_eff = min(max(Fx_r_cmd, 0.0), q_r);

% Front axle pure lateral Pacejka (passive front axle: Fx_f = 0)
zf = params.front.B .* alpha_f;
Fy_f = D_f .* sin(params.front.C .* atan(zf - params.front.E .* (zf - atan(zf))));

% Rear axle friction-circle lateral capacity with 5% floor to prevent
% infinite sqrt slope as Fx_r_eff -> q_r (C^0 piecewise smooth; strictly
% C^inf on the nominal mu=1.0 actuator box [0, 8500 N] where Fx_r < 0.9987*q_r)
eps_F = params.epsilon_F_ratio .* q_r;
Fy_r_cap = sqrt(max(q_r.^2 - Fx_r_eff.^2, eps_F.^2));

% Rear axle combined-slip lateral Pacejka
zr = params.rear.B .* alpha_r;
Fy_r = Fy_r_cap .* sin(params.rear.C .* atan(zr - params.rear.E .* (zr - atan(zr))));

if nargout >= 3
    alpha_lim = params.alpha_official_max_rad;
    out_f = abs(alpha_f) > alpha_lim;
    out_r = abs(alpha_r) > alpha_lim;

    info = struct();
    info.mu_scale = mu_scale;
    info.mu_scale_f = mu_scale_f;
    info.mu_scale_r = mu_scale_r;
    info.mu_f = mu_f;
    info.mu_r = mu_r;
    info.D_f = D_f;
    info.q_r = q_r;
    info.Fx_r_cmd = Fx_r_cmd;
    info.Fx_r_eff = Fx_r_eff;
    info.Fx_r_saturated_by_plant = (Fx_r_cmd > q_r) | (Fx_r_cmd < 0.0);
    info.Fy_r_cap = Fy_r_cap;
    info.alpha_official_max_rad = alpha_lim;
    info.alpha_f_out_of_domain = out_f;
    info.alpha_r_out_of_domain = out_r;
    info.alpha_f_out_count = sum(out_f(:));
    info.alpha_r_out_count = sum(out_r(:));
    info.alpha_f_extrap_ratio = mean(double(out_f(:)));
    info.alpha_r_extrap_ratio = mean(double(out_r(:)));
end
end
