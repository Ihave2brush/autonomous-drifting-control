function [ctrl_fn, ctrl_state, cfg] = linear_mpc(opts)
%LINEAR_MPC Condensed 5D Linear MPC controller with explicit actuator limits.
%
%   [ctrl_fn, ctrl_state, cfg] = linear_mpc()
%   [ctrl_fn, ctrl_state, cfg] = linear_mpc(opts)
%
% Reads frozen 5D linearized model (Ad5, Bd5, x5*, u*) from
% config/equilibrium_spec.json and shared Tier 1 weights (Q_5, R, P_5, K_5, N_p)
% from config/tier1_weights.json (identical weights to LQR-5D for strict
% apple-to-apple comparison).
%
% Formulates the condensed QP over horizon N_p (default 25 steps = 0.50 s)
% with terminal cost P_5 (= DARE solution of (Ad5, Bd5, Q_5, R)):
%   min_{U} 0.5 * U' * H * U + (F * dx0)' * U
%   s.t.    amplitude limits: |delta_k| <= 35 deg, 0 <= Fx_{r,k} <= 8500 N
%           rate limits:      |delta_k - delta_{k-1}| <= 90 deg/s * Ts
%                             |Fx_{r,k} - Fx_{r,k-1}| <= 15000 N/s * Ts
%                             with u_{-1} = u_prev
%
% Because terminal cost P_5 solves the infinite-horizon DARE, the first
% control move equals LQR-5D identically (to < 1e-12) whenever constraints
% are inactive.
%
% Options struct (all optional):
%   opts.solver_backend    - 'base_matlab' (default) | 'mathworks_toolbox'
%   opts.params_path       - path to config/vehicle_params.json
%   opts.eq_path           - path to config/equilibrium_spec.json
%   opts.weights_path      - path to config/tier1_weights.json
%   opts.N_p               - override prediction horizon (default: from tier1_weights.json)
%   opts.qp_opts           - struct forwarded to solve_qp_base (eps_abs, max_iter, etc.)
%   opts.override_weights  - optional struct with Q_5, R, P_5, K_5 (for unit testing)
%   opts.override_eq       - optional struct with Ad5, Bd5, x5_star, u_star, Ts_s
%
% Outputs:
%   ctrl_fn    - Standard evaluation harness handle:
%                  [u_cmd, ctrl_state, info] = ctrl_fn(x5, u_prev, t, ctrl_state)
%   ctrl_state - Initial controller state (shifted warm-start storage)
%   cfg        - Configuration struct (matrices H, F, A, cache, weights, eq)

root = fileparts(fileparts(mfilename('fullpath')));
if nargin < 1 || isempty(opts)
    opts = struct();
end

params_path  = get_opt(opts, 'params_path', fullfile(root, 'config', 'vehicle_params.json'));
eq_path      = get_opt(opts, 'eq_path', fullfile(root, 'config', 'equilibrium_spec.json'));
weights_path = get_opt(opts, 'weights_path', fullfile(root, 'config', 'tier1_weights.json'));
backend      = char(get_opt(opts, 'solver_backend', 'base_matlab'));

params = load_vehicle_params(params_path);

% Load 5D linearized equilibrium model
if isfield(opts, 'override_eq') && ~isempty(opts.override_eq)
    eq_d = opts.override_eq;
else
    assert(exist(eq_path, 'file') == 2, 'linear_mpc:MissingEqSpec', ...
        'Equilibrium spec not found: %s', eq_path);
    eq_raw = jsondecode(fileread(eq_path));
    if isfield(eq_raw, 'nominal') && isfield(eq_raw.nominal, 'drift')
        eq_d = eq_raw.nominal.drift;
    elseif isfield(eq_raw, 'drift_equilibrium')
        eq_d = eq_raw.drift_equilibrium;
    else
        eq_d = eq_raw;
    end
end

Ad = double(eq_d.Ad5);
Bd = double(eq_d.Bd5);
x5_star = double(eq_d.x5_star(:));
u_star  = double(eq_d.u_star(:));
if isfield(eq_d, 'Ts_s')
    Ts = double(eq_d.Ts_s);
else
    Ts = 0.02;
end

% Load shared Tier 1 weights (Q_5, R, P_5, K_5, N_p)
if isfield(opts, 'override_weights') && ~isempty(opts.override_weights)
    w = opts.override_weights;
else
    assert(exist(weights_path, 'file') == 2, 'linear_mpc:MissingWeights', ...
        'Tier 1 weights file not found: %s', weights_path);
    w = jsondecode(fileread(weights_path));
end

Q5 = double(w.Q_5);
R  = double(w.R);
P5 = double(w.P_5);
K5 = double(w.K_5);
if isfield(opts, 'N_p') && ~isempty(opts.N_p)
    N_p = round(double(opts.N_p));
elseif isfield(w, 'N_p') && ~isempty(w.N_p)
    N_p = round(double(w.N_p));
else
    N_p = 25;
end

nx = 5;
nu = 2;
n_var = nu * N_p;

% -------------------------------------------------------------------------
% Build condensed prediction matrices: X = S_x * dx0 + S_u * U
% -------------------------------------------------------------------------
S_x = zeros(nx * N_p, nx);
S_u = zeros(nx * N_p, nu * N_p);

A_pow = eye(nx);
for i = 1:N_p
    A_pow = Ad * A_pow;
    r_idx = ((i - 1) * nx + 1):(i * nx);
    S_x(r_idx, :) = A_pow;

    A_ij = eye(nx);
    for j = i:-1:1
        c_idx = ((j - 1) * nu + 1):(j * nu);
        S_u(r_idx, c_idx) = A_ij * Bd;
        A_ij = Ad * A_ij;
    end
end

% Block-diagonal cost matrices (terminal weight = DARE solution P_5)
Q_bar = zeros(nx * N_p, nx * N_p);
R_bar = zeros(nu * N_p, nu * N_p);
for i = 1:N_p
    r_idx = ((i - 1) * nx + 1):(i * nx);
    if i < N_p
        Q_bar(r_idx, r_idx) = Q5;
    else
        Q_bar(r_idx, r_idx) = P5;
    end
    c_idx = ((i - 1) * nu + 1):(i * nu);
    R_bar(c_idx, c_idx) = R;
end

H = 2.0 * (S_u.' * Q_bar * S_u + R_bar);
H = 0.5 * (H + H.');
F = 2.0 * (S_u.' * Q_bar * S_x);

% -------------------------------------------------------------------------
% Build constant linear constraint matrix A: l(u_prev) <= A * U <= u(u_prev)
%   Rows 1 .. 2*N_p         : amplitude bounds on du_0 .. du_{N_p-1}
%                             (row block 0 tightens with k=0 rate bound!)
%   Rows 2*N_p+1 .. 4*N_p-2 : inter-step rate bounds du_k - du_{k-1}, k=1..N_p-1
% Merging k=0 rate bound into row block 0 avoids duplicate linearly dependent
% constraints while enforcing both amplitude and rate limits identically.
% -------------------------------------------------------------------------
n_rate_inter = nu * (N_p - 1);
n_con = n_var + n_rate_inter;
A_con = zeros(n_con, n_var);
A_con(1:n_var, 1:n_var) = eye(n_var);
for k = 1:(N_p - 1)
    r_idx = n_var + (((k - 1) * nu + 1):(k * nu));
    c_prev = ((k - 1) * nu + 1):(k * nu);
    c_curr = (k * nu + 1):((k + 1) * nu);
    A_con(r_idx, c_prev) = -eye(nu);
    A_con(r_idx, c_curr) =  eye(nu);
end

u_min = [params.delta_min; params.Fx_r_min];
u_max = [params.delta_max; params.Fx_r_max_nominal];
du_max_step = [params.delta_rate_max * Ts; params.Fx_r_rate_max * Ts];

du_min_amp = u_min - u_star;
du_max_amp = u_max - u_star;

l_base = zeros(n_con, 1);
u_base = zeros(n_con, 1);
for k = 1:N_p
    idx = ((k - 1) * nu + 1):(k * nu);
    l_base(idx) = du_min_amp;
    u_base(idx) = du_max_amp;
end
for k = 1:(N_p - 1)
    idx = n_var + (((k - 1) * nu + 1):(k * nu));
    l_base(idx) = -du_max_step;
    u_base(idx) =  du_max_step;
end

% Pre-factorize QP once for fast online solves
qp_opts = get_opt(opts, 'qp_opts', struct());
qp_opts.solver_backend = backend;
if ~isfield(qp_opts, 'eps_abs'), qp_opts.eps_abs = 1e-6; end
if ~isfield(qp_opts, 'eps_rel'), qp_opts.eps_rel = 1e-8; end
if ~isfield(qp_opts, 'max_iter'), qp_opts.max_iter = 100; end
if ~isfield(qp_opts, 'polish'), qp_opts.polish = true; end

if strcmpi(backend, 'base_matlab')
    qp_cache = prep_qp_base(H, A_con, qp_opts);
else
    % Keep raw matrices in struct for toolbox backend (will throw cleanly if unavailable)
    qp_cache = struct('is_qp_cache', true, 'solver_backend', backend, ...
        'H', H, 'A', A_con, 'n', n_var, 'm', n_con);
end

cfg = struct();
cfg.N_p = N_p;
cfg.Ts = Ts;
cfg.nx = nx;
cfg.nu = nu;
cfg.n_var = n_var;
cfg.n_con = n_con;
cfg.Ad = Ad;
cfg.Bd = Bd;
cfg.Q5 = Q5;
cfg.R = R;
cfg.P5 = P5;
cfg.K5 = K5;
cfg.x5_star = x5_star;
cfg.u_star = u_star;
cfg.u_min = u_min;
cfg.u_max = u_max;
cfg.du_max_step = du_max_step;
cfg.H = H;
cfg.F = F;
cfg.A_con = A_con;
cfg.l_base = l_base;
cfg.u_base = u_base;
cfg.params = params;
cfg.qp_cache = qp_cache;
cfg.qp_opts = qp_opts;
cfg.solver_backend = backend;
cfg.unconstrained = logical(get_opt(opts, 'unconstrained', false));

ctrl_state = struct( ...
    'z_prev', zeros(n_var, 1), ...
    'y_prev', zeros(n_con, 1), ...
    'has_warm', false, ...
    'step_count', 0);

ctrl_fn = @(x5, u_prev, t, cs) mpc_step(x5, u_prev, t, cs, cfg);
end

% =========================================================================
% Online 50 Hz MPC Step
% =========================================================================
function [u_cmd, ctrl_state, info] = mpc_step(x5, u_prev, ~, ctrl_state, cfg)
x5 = double(x5(:));
u_prev = double(u_prev(:));

% Compute state deviation with wrapped course-angle error
dx5 = x5 - cfg.x5_star;
dx5(5) = polar_error_kinematics('wrap_angle', dx5(5));

% Clamp u_prev into physical amplitude box to guarantee k=0 feasibility
u_prev_feas = min(max(u_prev, cfg.u_min), cfg.u_max);
du_prev = u_prev_feas - cfg.u_star;

% Update k=0 merged amplitude + rate bounds
l_vec = cfg.l_base;
u_vec = cfg.u_base;
l_vec(1:2) = max(l_vec(1:2), du_prev - cfg.du_max_step);
u_vec(1:2) = min(u_vec(1:2), du_prev + cfg.du_max_step);

% Linear cost gradient
f_vec = cfg.F * dx5;

% Unconstrained ablation mode (#17): exact finite-horizon condensed optimum
% z* = -H^{-1} f without amplitude/rate constraints inside the optimizer
if cfg.unconstrained
    z_opt = -(cfg.H \ f_vec);
    u_cmd = cfg.u_star + z_opt(1:2);
    if isstruct(ctrl_state)
        ctrl_state.z_prev = z_opt;
        ctrl_state.has_warm = true;
        ctrl_state.step_count = ctrl_state.step_count + 1;
    end
    info = struct( ...
        'status', 0, ...
        'iterations', 1, ...
        'solver_backend', 'unconstrained_direct', ...
        'qp_solver_backend', 'unconstrained_direct', ...
        'fallback_used', false, ...
        'qp_strict_converged', true, ...
        'qp_feasible_maxiter', false, ...
        'qp_primal_res', 0.0, ...
        'qp_dual_res', 0.0, ...
        'qp_constraint_viol', 0.0);
    return;
end

% Shifted warm-start from previous optimal trajectory
step_opts = cfg.qp_opts;
if isstruct(ctrl_state) && isfield(ctrl_state, 'has_warm') && ctrl_state.has_warm
    z_shift = [ctrl_state.z_prev(3:end); ctrl_state.z_prev(end-1:end)];
    z_shift(1:2) = min(max(z_shift(1:2), l_vec(1:2)), u_vec(1:2));
    step_opts.z0 = z_shift;

    % Shift duals for amplitude block (1..2*N_p) and rate block (2*N_p+1..end)
    nv = cfg.n_var;
    y_amp = ctrl_state.y_prev(1:nv);
    y_amp_s = [y_amp(3:end); 0.0; 0.0];
    if cfg.n_con > nv
        y_rt = ctrl_state.y_prev((nv + 1):end);
        if numel(y_rt) >= 4
            y_rt_s = [y_rt(3:end); 0.0; 0.0];
        else
            y_rt_s = zeros(size(y_rt));
        end
        step_opts.y0 = [y_amp_s; y_rt_s];
    else
        step_opts.y0 = y_amp_s;
    end
end

% Solve QP (propagate drift:ToolboxUnavailable directly if mathworks_toolbox stub called)
if strcmpi(cfg.solver_backend, 'mathworks_toolbox')
    [z_opt, qp_info] = solve_qp_base(cfg.qp_cache, f_vec, l_vec, u_vec, step_opts);
else
    try
        [z_opt, qp_info] = solve_qp_base(cfg.qp_cache, f_vec, l_vec, u_vec, step_opts);
    catch
        z_opt = nan(cfg.n_var, 1);
        qp_info = struct('status', -1, 'iterations', 0, 'primal_res', inf, ...
            'dual_res', inf, 'constraint_viol', inf, 'y', zeros(cfg.n_con, 1), ...
            'fallback_used', true);
    end
end

% Deterministic saturated LQR-5D fallback if QP fails or returns nonfinite
actual_qp_backend = cfg.solver_backend;
if isfield(qp_info, 'solver_backend') && ~isempty(qp_info.solver_backend)
    actual_qp_backend = char(qp_info.solver_backend);
end
if qp_info.status < 0 || ~all(isfinite(z_opt))
    u_lqr_raw = cfg.u_star - cfg.K5 * dx5;
    u_cmd = apply_actuator_limits(u_lqr_raw, u_prev_feas, cfg.params, cfg.Ts);
    if isstruct(ctrl_state)
        ctrl_state.has_warm = false;
        ctrl_state.step_count = ctrl_state.step_count + 1;
    end
    info = struct( ...
        'status', -1, ...
        'iterations', qp_info.iterations, ...
        'solver_backend', cfg.solver_backend, ...
        'qp_solver_backend', actual_qp_backend, ...
        'fallback_used', true, ...
        'qp_strict_converged', false, ...
        'qp_feasible_maxiter', false, ...
        'qp_primal_res', qp_info.primal_res, ...
        'qp_dual_res', qp_info.dual_res, ...
        'qp_constraint_viol', qp_info.constraint_viol);
    return;
end

% Extract first control move u_0 = u* + du_0*
u_cmd = cfg.u_star + z_opt(1:2);

if isstruct(ctrl_state)
    ctrl_state.z_prev = z_opt;
    ctrl_state.y_prev = qp_info.y;
    ctrl_state.has_warm = true;
    ctrl_state.step_count = ctrl_state.step_count + 1;
end

info = struct( ...
    'status', qp_info.status, ...
    'iterations', qp_info.iterations, ...
    'solver_backend', cfg.solver_backend, ...
    'qp_solver_backend', actual_qp_backend, ...
    'fallback_used', false, ...
    'qp_strict_converged', logical(qp_info.status == 0), ...
    'qp_feasible_maxiter', logical(qp_info.status == 1), ...
    'qp_primal_res', qp_info.primal_res, ...
    'qp_dual_res', qp_info.dual_res, ...
    'qp_constraint_viol', qp_info.constraint_viol);
end

function val = get_opt(opts, field, default_val)
if isfield(opts, field) && ~isempty(opts.(field))
    val = opts.(field);
else
    val = default_val;
end
end
