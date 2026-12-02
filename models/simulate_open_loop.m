function sim = simulate_open_loop(x0, u_spec, params, opts)
%SIMULATE_OPEN_LOOP Fixed-step RK4 open-loop simulation for 6D or 8D vehicle state.
%
%   sim = simulate_open_loop(x0, u_spec, params, opts)
%
% Supported initial states:
%   6D: x0 = [vx; vy; r; X; Y; psi]
%   8D: x0 = [vx; vy; r; X; Y; psi; e_r; e_chi]
%
% Supported u_spec formats:
%   - Constant 2x1 (or 1x2) vector [delta_rad, Fx_r_cmd_N]
%   - Function handle @(t, x) returning [delta_rad; Fx_r_cmd_N]
%   - Precomputed N x 2 (or (N+1) x 2) array of [delta_rad, Fx_r_cmd_N] applied ZOH per step
%
% Options struct (all optional):
%   opts.dt                  - RK4 time step [s] (default: 0.002)
%   opts.T                   - Simulation duration [s] (default: 10.0)
%   opts.mu_scale            - Scalar, length-N/N+1 vector, or @(t) handle (default: 1.0)
%   opts.R_star              - Skidpad radius [m] (default: 25.0)
%   opts.center              - Skidpad center [Xc; Yc] [m] (default: [0; 0])
%   opts.zoh_per_step        - Hold u constant during each RK4 step (default: true)
%   opts.enable_termination  - Stop early on protocol limits (default: false)
%   opts.beta_max_rad        - Max |beta| if enable_termination (default: deg2rad(70))
%   opts.e_r_max_m           - Max |e_r| if enable_termination (default: 6.0)
%   opts.vx_min_m_s          - Min vx if enable_termination (default: 2.0)

if nargin < 4 || isempty(opts)
    opts = struct();
end

dt = get_opt(opts, 'dt', 0.002);
T  = get_opt(opts, 'T', 10.0);
mu_spec = get_opt(opts, 'mu_scale', 1.0);
R_star = get_opt(opts, 'R_star', 25.0);
center = get_opt(opts, 'center', [0.0; 0.0]);
zoh_per_step = get_opt(opts, 'zoh_per_step', true);
enable_termination = get_opt(opts, 'enable_termination', false);
beta_max_rad = get_opt(opts, 'beta_max_rad', deg2rad(70.0));
e_r_max_m = get_opt(opts, 'e_r_max_m', 6.0);
vx_min_m_s = get_opt(opts, 'vx_min_m_s', 2.0);

x0 = x0(:);
dim = numel(x0);
assert(dim == 6 || dim == 8, 'simulate_open_loop:InvalidStateDim', ...
    'x0 must have length 6 ([vx,vy,r,X,Y,psi]) or 8 ([...,e_r,e_chi]).');

N = round(T / dt);
assert(abs(N * dt - T) < 1e-9, 'simulate_open_loop:StepMismatch', ...
    'T must be an integer multiple of dt.');

t_vec = (0:N)' * dt;
X_hist = zeros(N + 1, dim);
U_hist = zeros(N + 1, 2);
mu_hist = zeros(N + 1, 1);

V_hist = zeros(N + 1, 1);
beta_hist = zeros(N + 1, 1);
alpha_f_hist = zeros(N + 1, 1);
alpha_r_hist = zeros(N + 1, 1);
Fy_f_hist = zeros(N + 1, 1);
Fy_r_hist = zeros(N + 1, 1);
Fy_r_cap_hist = zeros(N + 1, 1);
Fx_r_eff_hist = zeros(N + 1, 1);
out_f_hist = false(N + 1, 1);
out_r_hist = false(N + 1, 1);

x = x0;
terminated_early = false;
termination_reason = 'none';
last_idx = N + 1;

for k = 1:(N + 1)
    tk = t_vec(k);
    uk = eval_u(u_spec, tk, x, min(k, N));
    muk = eval_mu(mu_spec, tk, min(k, N));

    [~, diag] = vehicle_dynamics(x(1:3), uk, params, muk);

    X_hist(k, :) = x.';
    U_hist(k, :) = uk.';
    mu_hist(k) = muk;
    V_hist(k) = diag.V;
    beta_hist(k) = diag.beta;
    alpha_f_hist(k) = diag.alpha_f;
    alpha_r_hist(k) = diag.alpha_r;
    Fy_f_hist(k) = diag.Fy_f;
    Fy_r_hist(k) = diag.Fy_r;
    Fy_r_cap_hist(k) = diag.Fy_r_cap;
    Fx_r_eff_hist(k) = diag.Fx_r_eff;
    out_f_hist(k) = diag.alpha_f_out_of_domain;
    out_r_hist(k) = diag.alpha_r_out_of_domain;

    if ~all(isfinite(x))
        terminated_early = true;
        termination_reason = 'nonfinite';
        last_idx = k;
        break;
    end

    if enable_termination
        if abs(diag.beta) > beta_max_rad
            terminated_early = true;
            termination_reason = 'beta_exceeded';
            last_idx = k;
            break;
        elseif x(1) < vx_min_m_s
            terminated_early = true;
            termination_reason = 'vx_too_low';
            last_idx = k;
            break;
        else
            [er_chk, ~] = polar_error_kinematics('global_to_polar', x(4:6), x(1:3), R_star, center);
            if abs(er_chk) > e_r_max_m
                terminated_early = true;
                termination_reason = 'e_r_exceeded';
                last_idx = k;
                break;
            end
        end
    end

    if k <= N
        if zoh_per_step || ~isa(u_spec, 'function_handle')
            rhs = @(xs) coupled_rhs(xs, uk, params, muk, dim, R_star);
            x = rk4_step(rhs, x, dt);
        else
            rhs_t = @(ts, xs) coupled_rhs(xs, eval_u(u_spec, ts, xs, k), ...
                params, eval_mu(mu_spec, ts, k), dim, R_star);
            x = rk4_step(rhs_t, tk, x, dt);
        end
    end
end

% Trim arrays if stopped early
idx = 1:last_idx;
t_vec = t_vec(idx);
X_hist = X_hist(idx, :);
U_hist = U_hist(idx, :);
mu_hist = mu_hist(idx);
V_hist = V_hist(idx);
beta_hist = beta_hist(idx);
alpha_f_hist = alpha_f_hist(idx);
alpha_r_hist = alpha_r_hist(idx);
Fy_f_hist = Fy_f_hist(idx);
Fy_r_hist = Fy_r_hist(idx);
Fy_r_cap_hist = Fy_r_cap_hist(idx);
Fx_r_eff_hist = Fx_r_eff_hist(idx);
out_f_hist = out_f_hist(idx);
out_r_hist = out_r_hist(idx);

[e_r_global, e_chi_global] = polar_error_kinematics('global_to_polar', ...
    X_hist(:, 4:6), X_hist(:, 1:3), R_star, center);

sim = struct();
sim.t = t_vec;
sim.dt = dt;
sim.state_dim = dim;
sim.x = X_hist;
sim.u = U_hist;
sim.mu_scale = mu_hist;
sim.vx = X_hist(:, 1);
sim.vy = X_hist(:, 2);
sim.r  = X_hist(:, 3);
sim.X  = X_hist(:, 4);
sim.Y  = X_hist(:, 5);
sim.psi = X_hist(:, 6);
sim.V = V_hist;
sim.beta = beta_hist;
sim.beta_deg = rad2deg(beta_hist);
sim.alpha_f = alpha_f_hist;
sim.alpha_r = alpha_r_hist;
sim.alpha_f_deg = rad2deg(alpha_f_hist);
sim.alpha_r_deg = rad2deg(alpha_r_hist);
sim.Fy_f = Fy_f_hist;
sim.Fy_r = Fy_r_hist;
sim.Fy_r_cap = Fy_r_cap_hist;
sim.Fx_r_eff = Fx_r_eff_hist;
sim.alpha_f_out_of_domain = out_f_hist;
sim.alpha_r_out_of_domain = out_r_hist;
sim.alpha_f_out_count = sum(out_f_hist);
sim.alpha_r_out_count = sum(out_r_hist);
sim.alpha_f_extrap_ratio = mean(double(out_f_hist));
sim.alpha_r_extrap_ratio = mean(double(out_r_hist));
sim.alpha_f_max_abs_deg = max(abs(sim.alpha_f_deg));
sim.alpha_r_max_abs_deg = max(abs(sim.alpha_r_deg));
sim.e_r_from_global = e_r_global;
sim.e_chi_from_global = e_chi_global;

if dim == 8
    sim.e_r_ode = X_hist(:, 7);
    sim.e_chi_ode = X_hist(:, 8);
    sim.polar_er_max_diff = max(abs(sim.e_r_ode - e_r_global));
    sim.polar_echi_max_diff = max(abs(polar_error_kinematics('wrap_angle', ...
        sim.e_chi_ode - e_chi_global)));
end

sim.terminated_early = terminated_early;
sim.termination_reason = termination_reason;
sim.steps_completed = last_idx - 1;
end

function dx = coupled_rhs(x, u, params, mu_scale, dim, R_star)
dx3 = vehicle_dynamics(x(1:3), u, params, mu_scale);
dpose = vehicle_kinematics(x(4:6), x(1:3));
if dim == 6
    dx = [dx3; dpose];
else
    derr = polar_error_kinematics(x(7:8), x(1:3), dx3, R_star);
    dx = [dx3; dpose; derr];
end
end

function u = eval_u(u_spec, t, x, step_idx)
if isa(u_spec, 'function_handle')
    u = u_spec(t, x);
    u = u(:);
elseif isvector(u_spec) && numel(u_spec) == 2
    u = u_spec(:);
else
    u = u_spec(step_idx, :).';
end
end

function mu = eval_mu(mu_spec, t, step_idx)
if isa(mu_spec, 'function_handle')
    mu = mu_spec(t);
elseif isscalar(mu_spec)
    mu = mu_spec;
else
    mu = mu_spec(step_idx);
end
end

function val = get_opt(opts, field, default_val)
if isfield(opts, field) && ~isempty(opts.(field))
    val = opts.(field);
else
    val = default_val;
end
end
