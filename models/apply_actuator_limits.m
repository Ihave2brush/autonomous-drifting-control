function [u_applied, sat_flags] = apply_actuator_limits(u_cmd, u_prev, params, Ts)
%APPLY_ACTUATOR_LIMITS Unified physical actuator rate and amplitude limiter.
%
%   [u_applied, sat_flags] = apply_actuator_limits(u_cmd, u_prev, params, Ts)
%
% Placed strictly between ANY controller output u_cmd and the nonlinear
% vehicle plant so all controllers (LQR, Linear MPC, NMPC, RL) obey
% identical actuator constraints from config/vehicle_params.json:
%   - Steering angle delta:
%       |delta - delta_prev| <= delta_rate_max * Ts   (90 deg/s)
%       delta_min <= delta <= delta_max               (+/-35 deg)
%   - Rear axle longitudinal drive force Fx_r:
%       |Fx_r - Fx_r_prev| <= Fx_r_rate_max * Ts      (15,000 N/s)
%       Fx_r_min <= Fx_r <= Fx_r_max_nominal          ([0, 8500] N)
%
% Inputs:
%   u_cmd   - Raw controller command [delta_cmd_rad; Fx_r_cmd_N] (2x1 or 1x2)
%   u_prev  - Previously applied actuator command [delta_prev; Fx_r_prev],
%             or empty [] to enforce amplitude limits only
%   params  - Struct from load_vehicle_params()
%   Ts      - Control sample period [s] (optional, default: 0.02)
%
% Outputs:
%   u_applied - Actuator-limited command [delta_applied_rad; Fx_r_applied_N] (2x1)
%   sat_flags - Struct with logical indicators:
%                 .delta_amp_sat   - true if delta sits at +/-delta_max
%                 .delta_rate_sat  - true if |delta - delta_prev| hits rate limit
%                 .Fx_amp_sat      - true if Fx_r sits at [0, Fx_r_max_nominal]
%                 .Fx_rate_sat     - true if |Fx_r - Fx_r_prev| hits rate limit
%                 .any_sat         - true if any of the four flags is true
%                 .nonfinite       - true if u_cmd (or non-empty u_prev) is nonfinite

if nargin < 4 || isempty(Ts)
    Ts = 0.02;
end

u_cmd = double(u_cmd(:));
assert(numel(u_cmd) == 2, 'apply_actuator_limits:InvalidInput', ...
    'u_cmd must be a 2-element vector [delta_rad; Fx_r_N].');
assert(isscalar(Ts) && isfinite(Ts) && Ts > 0, ...
    'apply_actuator_limits:InvalidTs', 'Ts must be a positive finite scalar.');

has_prev = ~isempty(u_prev);
if has_prev
    u_prev = double(u_prev(:));
    assert(numel(u_prev) == 2, 'apply_actuator_limits:InvalidPrev', ...
        'u_prev must be empty or a 2-element vector [delta_prev; Fx_r_prev].');
end

% Limits strictly read from frozen vehicle_params struct
delta_min = params.delta_min;
delta_max = params.delta_max;
max_ddelta = params.delta_rate_max * Ts;

Fx_min = params.Fx_r_min;
Fx_max = params.Fx_r_max_nominal;
max_dFx = params.Fx_r_rate_max * Ts;

% Boundary detection tolerances (captures both clipped commands and
% optimization solvers sitting directly on box/rate bounds)
tol_delta = 1e-7;  % [rad] (~5.7e-6 deg)
tol_Fx    = 1e-4;  % [N]

% Preserve nonfinite values explicitly (avoid MATLAB min/max masking NaN)
nonfinite_flag = ~all(isfinite(u_cmd)) || (has_prev && ~all(isfinite(u_prev)));

% --- Steering channel (delta) ---
if ~isfinite(u_cmd(1)) || (has_prev && ~isfinite(u_prev(1)))
    delta_app = NaN;
    delta_amp_sat = false;
    delta_rate_sat = false;
else
    if has_prev
        delta_rl = min(max(u_cmd(1), u_prev(1) - max_ddelta), u_prev(1) + max_ddelta);
    else
        delta_rl = u_cmd(1);
    end
    delta_app = min(max(delta_rl, delta_min), delta_max);

    delta_amp_sat = (delta_app >= delta_max - tol_delta) || (delta_app <= delta_min + tol_delta);
    delta_rate_sat = has_prev && (abs(delta_app - u_prev(1)) >= max_ddelta - tol_delta);
end

% --- Rear longitudinal drive channel (Fx_r) ---
if ~isfinite(u_cmd(2)) || (has_prev && ~isfinite(u_prev(2)))
    Fx_app = NaN;
    Fx_amp_sat = false;
    Fx_rate_sat = false;
else
    if has_prev
        Fx_rl = min(max(u_cmd(2), u_prev(2) - max_dFx), u_prev(2) + max_dFx);
    else
        Fx_rl = u_cmd(2);
    end
    Fx_app = min(max(Fx_rl, Fx_min), Fx_max);

    Fx_amp_sat = (Fx_app >= Fx_max - tol_Fx) || (Fx_app <= Fx_min + tol_Fx);
    Fx_rate_sat = has_prev && (abs(Fx_app - u_prev(2)) >= max_dFx - tol_Fx);
end

u_applied = [delta_app; Fx_app];

sat_flags = struct( ...
    'delta_amp_sat', logical(delta_amp_sat), ...
    'delta_rate_sat', logical(delta_rate_sat), ...
    'Fx_amp_sat', logical(Fx_amp_sat), ...
    'Fx_rate_sat', logical(Fx_rate_sat), ...
    'any_sat', logical(delta_amp_sat || delta_rate_sat || Fx_amp_sat || Fx_rate_sat), ...
    'nonfinite', logical(nonfinite_flag));
end
