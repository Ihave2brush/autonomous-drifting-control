function result = solve_equilibrium(V, R, params, opts)
%SOLVE_EQUILIBRIUM Solve steady-state circular cornering & drifting equilibria.
%
%   result = solve_equilibrium(V, R, params, opts)
%
% Finds all steady-state circular equilibria (dvx = dvy = dr = 0) at fixed
% speed V [m/s], radius R [m], friction multiplier mu_scale, and turn
% direction s in {+1 (CCW), -1 (CW)}, where:
%   r  = s * V / R
%   vx = V * cos(beta)
%   vy = V * sin(beta)
% solving for z = [beta; delta; Fx_r].
%
% Solver backends (opts.solver_backend):
%   - 'base_matlab' (default): Damped Newton-Raphson with backtracking line
%     search and exact analytical Jacobian derived via Symbolic Math Toolbox
%     (cached via persistent matlabFunction). Zero Optimization Toolbox use.
%   - 'mathworks_toolbox': Reserved interface using Optimization Toolbox
%     fsolve for future DOC-03 Sec. 4.7 cross-validation; throws
%     'drift:ToolboxUnavailable' if fsolve is not installed.
%
% Options (all optional):
%   opts.mu_scale        - Road friction scale factor (default: 1.0)
%   opts.direction       - 'CCW' (+1, default) or 'CW' (-1) or +1/-1
%   opts.solver_backend  - 'base_matlab' (default) | 'mathworks_toolbox'
%   opts.tol_res         - Infinity-norm residual target (default: 1e-11)
%   opts.max_iter        - Max Newton iterations per seed (default: 80)
%   opts.beta_scan_deg   - 1D manifold scan grid for branch discovery (default: -65:0.2:10)
%   opts.delta_max_rad   - Steering limit for feasibility check (default: params.delta_max)
%   opts.Fx_max_ratio    - Max Fx_r/(mu_r*Fz_r) for drift feasibility (default: 0.90)

if nargin < 4 || isempty(opts)
    opts = struct();
end

mu_scale = get_opt(opts, 'mu_scale', 1.0);
dir_spec = get_opt(opts, 'direction', 'CCW');
backend  = lower(char(get_opt(opts, 'solver_backend', 'base_matlab')));
tol_res  = get_opt(opts, 'tol_res', 1e-11);
max_iter = get_opt(opts, 'max_iter', 80);
beta_scan_deg = get_opt(opts, 'beta_scan_deg', -65.0:0.2:10.0);
delta_max_rad = get_opt(opts, 'delta_max_rad', params.delta_max);
Fx_max_ratio  = get_opt(opts, 'Fx_max_ratio', 0.90);

assert(V > 0 && isfinite(V), 'solve_equilibrium:InvalidV', 'V must be positive finite.');
assert(R > 0 && isfinite(R), 'solve_equilibrium:InvalidR', 'R must be positive finite.');
assert(mu_scale > 0 && isfinite(mu_scale), 'solve_equilibrium:InvalidMu', 'mu_scale must be positive finite.');

if ischar(dir_spec) || isstring(dir_spec)
    dir_str = upper(char(dir_spec));
    if strcmp(dir_str, 'CCW')
        s = 1.0;
    elseif strcmp(dir_str, 'CW')
        s = -1.0;
    else
        error('solve_equilibrium:InvalidDirection', 'direction must be CCW or CW.');
    end
else
    s = sign(double(dir_spec));
    assert(s == 1 || s == -1, 'solve_equilibrium:InvalidDirection', 'direction_sign must be +1 or -1.');
    if s > 0, dir_str = 'CCW'; else, dir_str = 'CW'; end
end

if strcmp(backend, 'mathworks_toolbox')
    if exist('fsolve', 'file') ~= 2
        error('drift:ToolboxUnavailable', ...
            ['solver_backend ''mathworks_toolbox'' requires Optimization Toolbox (fsolve), ', ...
             'which is not installed in this MATLAB environment. Use ''base_matlab''.']);
    end
elseif ~strcmp(backend, 'base_matlab')
    error('solve_equilibrium:UnknownBackend', ...
        'Unknown solver_backend "%s". Expected ''base_matlab'' or ''mathworks_toolbox''.', backend);
end

r_star = s * V / R;
q_r = mu_scale * params.rear.mu_nom * params.Fz_r;
Fx_cap_feasible = min(params.Fx_r_max_cap, Fx_max_ratio * q_r);

% Compile cached Symbolic Math Toolbox exact analytical equilibrium Jacobian once
sym_funcs = get_symbolic_eq_functions();

% Pack parameter vector for fast compiled symbolic evaluation
pvec = [V, R, s, mu_scale, params.m, params.Iz, params.lf, params.lr, ...
        params.Fz_f, params.Fz_r, ...
        params.front.B, params.front.C, params.front.E, params.front.mu_nom, ...
        params.rear.B,  params.rear.C,  params.rear.E,  params.rear.mu_nom];

% 1) Discover candidate seeds via exact 1D manifold scan + structured multi-start
seeds = build_multistart_seeds(V, R, s, mu_scale, params, beta_scan_deg);

% 2) Refine each seed using selected backend
raw_roots = [];
for k = 1:size(seeds, 1)
    z0 = seeds(k, :).'; % [beta; delta; u_fx] where Fx_r = u_fx * q_r
    if strcmp(backend, 'base_matlab')
        [z_sol, res_inf, converged, n_iter] = solve_newton_damped( ...
            z0, pvec, V, R, s, mu_scale, q_r, params, sym_funcs, tol_res, max_iter);
    else
        [z_sol, res_inf, converged, n_iter] = solve_fsolve_backend( ...
            z0, V, R, s, mu_scale, q_r, params, tol_res, max_iter);
    end

    if converged && res_inf < max(tol_res * 100, 1e-8)
        entry = build_eq_entry(z_sol, V, R, s, mu_scale, q_r, params, ...
            delta_max_rad, Fx_cap_feasible, res_inf, n_iter, backend);
        if isempty(raw_roots)
            raw_roots = entry;
        elseif ~is_duplicate_root(raw_roots, entry, q_r)
            raw_roots(end + 1) = entry; %#ok<AGROW>
        end
    end
end

% 3) Sort & categorize discovered equilibria
if ~isempty(raw_roots)
    [~, ord] = sort([raw_roots.beta_deg], 'descend');
    raw_roots = raw_roots(ord);
end

normal_eq = [];
drift_branches = [];
drift_eq = [];

for k = 1:numel(raw_roots)
    e = raw_roots(k);
    if strcmp(e.branch_type, 'normal')
        if isempty(normal_eq) || abs(e.beta_rad) < abs(normal_eq.beta_rad)
            normal_eq = e;
        end
    elseif strcmp(e.branch_type, 'drift_countersteer')
        if isempty(drift_branches)
            drift_branches = e;
        else
            drift_branches(end + 1) = e; %#ok<AGROW>
        end
    end
end

% Primary drift equilibrium: feasible countersteer branch with smallest |beta|
% (moderate drift branch with pre-peak steerable front axle & widest control margin)
if ~isempty(drift_branches)
    [~, idx_mod] = min(abs([drift_branches.beta_rad]));
    drift_eq = drift_branches(idx_mod);
end

result = struct();
result.solver_backend = backend;
result.V = V;
result.R = R;
result.mu_scale = mu_scale;
result.direction = dir_str;
result.direction_sign = s;
result.r_star = r_star;
result.a_c_m_s2 = V^2 / R;
result.a_c_g = (V^2 / R) / params.g;
result.a_c_over_mu_r_g = (V^2 / R) / (mu_scale * params.rear.mu_nom * params.g);
result.q_r_N = q_r;
result.num_seeds_tested = size(seeds, 1);
result.all_equilibria = raw_roots;
result.has_normal = ~isempty(normal_eq);
result.normal = normal_eq;
result.has_drift = ~isempty(drift_eq);
result.drift = drift_eq;
result.drift_branches = drift_branches;
end

% =========================================================================
% Compiled Symbolic Math Toolbox exact residual & analytical Jacobian
% =========================================================================
function funcs = get_symbolic_eq_functions()
persistent cached_funcs
if ~isempty(cached_funcs)
    funcs = cached_funcs;
    return
end

beta_s  = sym('beta_s',  'real');
delta_s = sym('delta_s', 'real');
u_fx_s  = sym('u_fx_s',  'real');

V_s        = sym('V_s',        'real');
R_s        = sym('R_s',        'real');
s_dir      = sym('s_dir',      'real');
mu_scale_s = sym('mu_scale_s', 'real');
m_s        = sym('m_s',        'real');
Iz_s       = sym('Iz_s',       'real');
lf_s       = sym('lf_s',       'real');
lr_s       = sym('lr_s',       'real');
Fz_f_s     = sym('Fz_f_s',     'real');
Fz_r_s     = sym('Fz_r_s',     'real');
Bf_s       = sym('Bf_s',       'real');
Cf_s       = sym('Cf_s',       'real');
Ef_s       = sym('Ef_s',       'real');
mu_nf_s    = sym('mu_nf_s',    'real');
Br_s       = sym('Br_s',       'real');
Cr_s       = sym('Cr_s',       'real');
Er_s       = sym('Er_s',       'real');
mu_nr_s    = sym('mu_nr_s',    'real');

r  = s_dir * V_s / R_s;
vx = V_s * cos(beta_s);
vy = V_s * sin(beta_s);

cd = cos(delta_s);
sd = sin(delta_s);
vxf_t =  vx * cd + (vy + lf_s * r) * sd;
vyf_t = -vx * sd + (vy + lf_s * r) * cd;

% Smooth exact forward-domain slip angles (vxf_t > 0, vx > 0)
alpha_f = -atan(vyf_t / vxf_t);
alpha_r = -atan((vy - lr_s * r) / vx);

Df = mu_scale_s * mu_nf_s * Fz_f_s;
qr = mu_scale_s * mu_nr_s * Fz_r_s;
Fx_r = u_fx_s * qr;

zf = Bf_s * alpha_f;
Fy_f = Df * sin(Cf_s * atan(zf - Ef_s * (zf - atan(zf))));

% Interior of floor-regularized friction circle (0 <= u_fx < sqrt(1 - eps^2) = 0.99875)
Fy_r_cap = qr * sqrt(1 - u_fx_s^2);
zr = Br_s * alpha_r;
Fy_r = Fy_r_cap * sin(Cr_s * atan(zr - Er_s * (zr - atan(zr))));

Fx_f_body = -Fy_f * sd;
Fy_f_body =  Fy_f * cd;

dvx = (Fx_f_body + Fx_r) / m_s + r * vy;
dvy = (Fy_f_body + Fy_r) / m_s - r * vx;
dr  = (lf_s * Fy_f_body - lr_s * Fy_r) / Iz_s;

F_sym = [dvx; dvy; dr];
z_sym = [beta_s; delta_s; u_fx_s];
J_sym = jacobian(F_sym, z_sym);

p_sym = [V_s, R_s, s_dir, mu_scale_s, m_s, Iz_s, lf_s, lr_s, Fz_f_s, Fz_r_s, ...
         Bf_s, Cf_s, Ef_s, mu_nf_s, Br_s, Cr_s, Er_s, mu_nr_s];

cached_funcs = struct();
cached_funcs.J_fun = matlabFunction(J_sym, 'Vars', {z_sym, p_sym});
cached_funcs.F_fun = matlabFunction(F_sym, 'Vars', {z_sym, p_sym});
funcs = cached_funcs;
end

% =========================================================================
% Exhaustive 1D manifold crossing detector + structured multi-start seeds
% =========================================================================
function seeds = build_multistart_seeds(V, R, s, mu_scale, params, beta_scan_deg)
r = s * V / R;
q_r = mu_scale * params.rear.mu_nom * params.Fz_r;
betas = s * deg2rad(beta_scan_deg(:)); % flips symmetrically for CW if s=-1

seeds_list = [];
prev_res = NaN;
prev_z = [0; 0; 0];

for k = 1:numel(betas)
    b = betas(k);
    vx = V * cos(b);
    vy = V * sin(b);
    if vx <= 0.5
        prev_res = NaN;
        continue;
    end
    Fyr_req   = (params.lf / params.L) * params.m * r * vx;
    Fyf_b_req = (params.lr / params.L) * params.m * r * vx;
    ar = -atan2(vy - params.lr * r, vx);
    zr = params.rear.B * ar;
    sr = sin(params.rear.C * atan(zr - params.rear.E * (zr - atan(zr))));
    if abs(sr) < 1e-9
        prev_res = NaN;
        continue;
    end
    cap = Fyr_req / sr;
    if cap > 0 && cap <= q_r
        u_fx = sqrt(max(0.0, 1.0 - (cap / q_r)^2));
        if u_fx <= 0.995
            Fx = u_fx * q_r;
            if abs(Fyf_b_req) > 1e-6
                d = atan((Fx + params.m * r * vy) / Fyf_b_req);
            else
                prev_res = NaN;
                continue;
            end
            dx = vehicle_dynamics([vx; vy; r], [d; Fx], params, mu_scale);
            res = dx(3);
            z_cur = [b, d, u_fx];
            if ~isnan(prev_res) && (prev_res * res <= 0 || abs(res) < 0.05)
                % Interpolate midpoint seed near sign crossing
                z_mid = 0.5 * (prev_z + z_cur);
                seeds_list(end + 1, :) = z_mid; %#ok<AGROW>
            end
            prev_res = res;
            prev_z = z_cur;
        else
            prev_res = NaN;
        end
    else
        prev_res = NaN;
    end
end

% Add structured fallback multi-start seeds (normal grip + moderate/deep drift)
fixed_seeds = [
    s * deg2rad( 1.5), s * deg2rad( 6.0), 0.03;
    s * deg2rad( 0.5), s * deg2rad( 5.0), 0.05;
    s * deg2rad(-2.0), s * deg2rad( 4.0), 0.08;
    s * deg2rad(-10.0), s * deg2rad(-4.0), 0.25;
    s * deg2rad(-15.0), s * deg2rad(-9.0), 0.30;
    s * deg2rad(-20.0), s * deg2rad(-14.0), 0.36;
    s * deg2rad(-28.0), s * deg2rad(-22.0), 0.45;
    s * deg2rad(-36.0), s * deg2rad(-31.0), 0.56
];

if isempty(seeds_list)
    seeds = fixed_seeds;
else
    seeds = [seeds_list; fixed_seeds];
end
end

% =========================================================================
% Damped Newton-Raphson with Symbolic analytical Jacobian & line search
% =========================================================================
function [z, res_inf, converged, iter] = solve_newton_damped( ...
    z0, pvec, V, R, s, mu_scale, q_r, params, sym_funcs, tol_res, max_iter)
z = z0(:);
% Clamp initial guess into smooth forward interior
z(1) = max(min(z(1), deg2rad(75.0)), deg2rad(-75.0));
z(2) = max(min(z(2), deg2rad(75.0)), deg2rad(-75.0));
z(3) = max(min(z(3), 0.990), 1e-6);

r = s * V / R;
converged = false;
iter = 0;

f = eval_plant_res(z, V, r, q_r, params, mu_scale);
res_inf = norm(f, inf);
res_2 = norm(f, 2);

for iter = 1:max_iter
    if res_inf < tol_res
        converged = true;
        return
    end

    J = sym_funcs.J_fun(z, pvec);
    if any(~isfinite(J(:)))
        return
    end

    % Pure Newton step, with Levenberg-Marquardt damping if ill-conditioned
    if rcond(J) > 1e-12
        dz = -J \ f;
    else
        lam = 1e-6 * max(1.0, norm(J, 'fro')^2);
        dz = -(J.' * J + lam * eye(3)) \ (J.' * f);
    end

    if any(~isfinite(dz))
        return
    end

    % Limit max single-step jump to prevent wild domain jumps
    max_dz = max(abs(dz ./ [0.25; 0.25; 0.25]));
    if max_dz > 1.0
        dz = dz / max_dz;
    end

    % Backtracking Armijo-style line search within smooth forward domain
    alpha = 1.0;
    accepted = false;
    for ls = 1:30
        zt = z + alpha * dz;
        if is_valid_domain(zt, V, r, params)
            ft = eval_plant_res(zt, V, r, q_r, params, mu_scale);
            ft_2 = norm(ft, 2);
            if isfinite(ft_2) && ft_2 < (1.0 - 1e-4 * alpha) * res_2
                z = zt;
                f = ft;
                res_2 = ft_2;
                res_inf = norm(f, inf);
                accepted = true;
                break
            end
        end
        alpha = 0.5 * alpha;
    end

    if ~accepted
        % One regularized Gauss-Newton fallback attempt
        lam = 1e-3;
        dz_lm = -(J.' * J + lam * eye(3)) \ (J.' * f);
        alpha = 0.5;
        for ls = 1:15
            zt = z + alpha * dz_lm;
            if is_valid_domain(zt, V, r, params)
                ft = eval_plant_res(zt, V, r, q_r, params, mu_scale);
                ft_2 = norm(ft, 2);
                if isfinite(ft_2) && ft_2 < res_2
                    z = zt; f = ft; res_2 = ft_2; res_inf = norm(f, inf);
                    accepted = true;
                    break
                end
            end
            alpha = 0.5 * alpha;
        end
        if ~accepted
            break
        end
    end
end

converged = (res_inf < tol_res);
end

function [z, res_inf, converged, iter] = solve_fsolve_backend( ...
    z0, V, R, s, mu_scale, q_r, params, tol_res, max_iter)
r = s * V / R;
fsolve_opts = optimoptions('fsolve', 'Display', 'off', ...
    'FunctionTolerance', tol_res, 'StepTolerance', 1e-12, ...
    'MaxIterations', max_iter);
[z, fval, exitflag, output] = fsolve( ...
    @(zt) eval_plant_res(zt, V, r, q_r, params, mu_scale), z0, fsolve_opts);
res_inf = norm(fval, inf);
converged = (exitflag > 0) && is_valid_domain(z, V, r, params) && (res_inf < tol_res);
iter = output.iterations;
end

function f = eval_plant_res(z, V, r, q_r, params, mu_scale)
beta = z(1);
delta = z(2);
Fx_r = z(3) * q_r;
x3 = [V * cos(beta); V * sin(beta); r];
f = vehicle_dynamics(x3, [delta; Fx_r], params, mu_scale);
end

function ok = is_valid_domain(z, V, r, params)
beta = z(1);
delta = z(2);
u_fx = z(3);
if any(~isfinite(z))
    ok = false; return
end
if abs(beta) >= deg2rad(78.0) || abs(delta) >= deg2rad(78.0) || u_fx < 0.0 || u_fx > 0.996
    ok = false; return
end
vx = V * cos(beta);
vy = V * sin(beta);
vxf_t = vx * cos(delta) + (vy + params.lf * r) * sin(delta);
ok = (vx > 0.5) && (vxf_t > 0.5);
end

function entry = build_eq_entry(z, V, R, s, mu_scale, q_r, params, ...
    delta_max_rad, Fx_cap_feasible, res_inf, n_iter, backend)
beta = z(1);
delta = z(2);
u_fx = z(3);
Fx_r = u_fx * q_r;
r_star = s * V / R;
vx = V * cos(beta);
vy = V * sin(beta);
x3 = [vx; vy; r_star];
u  = [delta; Fx_r];

[dx, diag] = vehicle_dynamics(x3, u, params, mu_scale);
res_plant_inf = norm(dx, inf);

% Classify equilibrium branch physically
is_countersteer = (s * beta < -deg2rad(2.0)) && (s * delta < 0.0);
is_within_limits = (abs(delta) <= delta_max_rad) && (Fx_r >= 0.0) && (Fx_r <= Fx_cap_feasible);
is_pre_peak_both = (abs(diag.alpha_f) <= params.front.alpha_peak_rad * 1.05) && ...
                   (abs(diag.alpha_r) <= params.rear.alpha_peak_rad * 1.05);

if is_countersteer && is_within_limits
    btype = 'drift_countersteer';
elseif is_countersteer
    btype = 'drift_countersteer_overlimit';
elseif (s * delta > 0.0) && is_pre_peak_both && is_within_limits
    btype = 'normal';
else
    btype = 'saturated_positive_steer';
end

entry = struct();
entry.branch_type = btype;
entry.V_m_s = V;
entry.R_m = R;
entry.mu_scale = mu_scale;
entry.direction_sign = s;
entry.vx_star = vx;
entry.vy_star = vy;
entry.r_star = r_star;
entry.beta_rad = beta;
entry.beta_deg = rad2deg(beta);
entry.delta_rad = delta;
entry.delta_deg = rad2deg(delta);
entry.Fx_r_N = Fx_r;
entry.Fx_r_ratio = u_fx;
entry.x3_star = x3;
entry.x5_star = [vx; vy; r_star; 0.0; 0.0];
entry.u_star = u;
entry.alpha_f_rad = diag.alpha_f;
entry.alpha_f_deg = rad2deg(diag.alpha_f);
entry.alpha_r_rad = diag.alpha_r;
entry.alpha_r_deg = rad2deg(diag.alpha_r);
entry.Fy_f_N = diag.Fy_f;
entry.Fy_r_N = diag.Fy_r;
entry.Fy_r_cap_N = diag.Fy_r_cap;
entry.alpha_f_in_official_domain = ~diag.alpha_f_out_of_domain;
entry.alpha_r_in_official_domain = ~diag.alpha_r_out_of_domain;
entry.within_actuator_limits = is_within_limits;
entry.residual_inf = max(res_inf, res_plant_inf);
entry.iterations = n_iter;
entry.solver_backend = backend;
end

function dup = is_duplicate_root(roots, cand, q_r)
dup = false;
for i = 1:numel(roots)
    d_beta  = abs(roots(i).beta_rad - cand.beta_rad);
    d_delta = abs(roots(i).delta_rad - cand.delta_rad);
    d_fx    = abs(roots(i).Fx_r_N - cand.Fx_r_N) / max(q_r, 1.0);
    if max([d_beta, d_delta, d_fx]) < 1e-4
        dup = true;
        return
    end
end
end

function val = get_opt(opts, field, default_val)
if isfield(opts, field) && ~isempty(opts.(field))
    val = opts.(field);
else
    val = default_val;
end
end
