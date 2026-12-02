function [ctrl_fn, ctrl_state, cfg] = nmpc_controller(opts)
%NMPC_CONTROLLER 5D RTI / Adaptive Gauss-Newton SQP Nonlinear MPC controller.
%
%   [ctrl_fn, ctrl_state, cfg] = nmpc_controller()
%   [ctrl_fn, ctrl_state, cfg] = nmpc_controller(opts)
%
% Formulates a condensed multiple-shooting / sequential Gauss-Newton SQP NMPC
% over horizon N_p (default 25 steps = 0.50 s) using pure-numeric nonlinear
% 5D dynamics and exact analytical variational-RK4 Jacobians generated offline
% by controllers/generate_nmpc_dynamics.m (zero symbolic calls online).
%
% Minimizes the frozen Tier 1 quadratic tracking cost (Q_5, R, P_5) from
% config/tier1_weights.json subject to explicit actuator amplitude & rate
% constraints at every stage k = 0 .. N_p - 1 via controllers/solve_qp_base.m:
%   |delta_k| <= 35 deg,  0 <= Fx_{r,k} <= 8500 N,
%   |delta_k - delta_{k-1}| <= 90 deg/s * Ts,
%   |Fx_{r,k} - Fx_{r,k-1}| <= 15000 N/s * Ts, with u_{-1} = u_prev.
%
% Standardized opts.solver_backend:
%   - 'base_matlab' (default): Base MATLAB Gauss-Newton SQP + solve_qp_base
%   - 'mathworks_toolbox': checks exist('nlmpc','file'); throws
%     'drift:ToolboxUnavailable' mentioning Model Predictive Control Toolbox
%     if absent.
%
% Key options (all optional):
%   opts.solver_backend    - 'base_matlab' (default) | 'mathworks_toolbox'
%   opts.N_p               - prediction horizon steps (default: from tier1_weights.json = 25)
%   opts.Q5, opts.R, opts.P5 - optional weight overrides (default: aligned Tier 1 weights)
%   opts.P_scale           - scalar multiplier on terminal weight P_5 (default: 1.0)
%   opts.max_sqp_iters     - max SQP iterations for large perturbations (default: 4)
%   opts.mid_sqp_iters     - max SQP iterations for moderate perturbations (default: 2)
%   opts.rti_err_thresh    - scaled state error below which 1 RTI iter runs (default: 0.5)
%   opts.large_err_thresh  - scaled state error above which max_sqp_iters runs (default: 2.0)
%   opts.lm_init           - initial Levenberg-Marquardt damping factor (default: 1e-4)
%   opts.lm_min            - minimum LM factor (default: 0.0)
%   opts.lm_max            - maximum LM factor (default: 1e3)
%   opts.sqp_step_tol      - normalized control step convergence tol (default: 2e-3)
%   opts.sqp_cost_rel_tol  - relative cost decrease stopping tol (default: 1e-3)
%   opts.qp_opts           - struct forwarded to solve_qp_base
%   opts.force_fallback    - logical test hook to inject QP failure (default: false)
%
% Outputs:
%   ctrl_fn    - Standard evaluation harness handle:
%                  [u_cmd, ctrl_state, info] = ctrl_fn(x5, u_prev, t, ctrl_state)
%                info fields: status, iterations, solver_backend, fallback_used,
%                sqp_iters, qp_iters, qp_constraint_viol, cost, defect_norm
%   ctrl_state - Initial controller state (shifted warm-start trajectory & duals)
%   cfg        - Configuration struct

root = fileparts(fileparts(mfilename('fullpath')));
gen_dir = fullfile(root, 'controllers', 'generated');
if exist(gen_dir, 'dir')
    addpath(gen_dir);
end

if nargin < 1 || isempty(opts)
    opts = struct();
end

backend = lower(char(get_opt(opts, 'solver_backend', 'base_matlab')));
if strcmpi(backend, 'mathworks_toolbox')
    if exist('nlmpc', 'file') ~= 2 && exist('nlmpc', 'file') ~= 6
        error('drift:ToolboxUnavailable', ...
            ['solver_backend=''mathworks_toolbox'' requires MathWorks Model Predictive ' ...
             'Control Toolbox (nlmpc), which is not installed in this MATLAB environment. ' ...
             'Use solver_backend=''base_matlab'' instead.']);
    end
end

% Ensure generated pure-numeric dynamics exist
assert(exist('nmpc_disc_step', 'file') == 2 && exist('nmpc_disc_step_jac', 'file') == 2, ...
    'nmpc_controller:MissingGeneratedDynamics', ...
    'Generated dynamics not found in %s. Run generate_nmpc_dynamics() first.', gen_dir);

params_path  = get_opt(opts, 'params_path', fullfile(root, 'config', 'vehicle_params.json'));
eq_path      = get_opt(opts, 'eq_path', fullfile(root, 'config', 'equilibrium_spec.json'));
weights_path = get_opt(opts, 'weights_path', fullfile(root, 'config', 'tier1_weights.json'));

params = load_vehicle_params(params_path);

% Load nominal drift equilibrium
if isfield(opts, 'override_eq') && ~isempty(opts.override_eq)
    eq_d = opts.override_eq;
else
    assert(exist(eq_path, 'file') == 2, 'nmpc_controller:MissingEqSpec', ...
        'Equilibrium spec not found: %s', eq_path);
    eq_raw = jsondecode(fileread(eq_path));
    if isfield(eq_raw, 'nominal') && isfield(eq_raw.nominal, 'drift')
        eq_d = eq_raw.nominal.drift;
    else
        eq_d = eq_raw;
    end
end

x5_star = double(eq_d.x5_star(:));
u_star  = double(eq_d.u_star(:));
beta_star = atan2(x5_star(2), x5_star(1));
r_star  = x5_star(3);
R_star  = double(get_opt(opts, 'R_star', eq_d.R_m));
if isfield(eq_d, 'Ts_s')
    Ts = double(eq_d.Ts_s);
else
    Ts = 0.02;
end

% Load frozen Tier 1 weights
if isfield(opts, 'override_weights') && ~isempty(opts.override_weights)
    w = opts.override_weights;
else
    assert(exist(weights_path, 'file') == 2, 'nmpc_controller:MissingWeights', ...
        'Tier 1 weights file not found: %s', weights_path);
    w = jsondecode(fileread(weights_path));
end

Q5 = double(get_opt(opts, 'Q5', w.Q_5));
R  = double(get_opt(opts, 'R',  w.R));
P_scale = double(get_opt(opts, 'P_scale', 1.0));
P5 = P_scale * double(get_opt(opts, 'P5', w.P_5));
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
n_rate_inter = nu * (N_p - 1);
n_con = n_var + n_rate_inter;

% Constant linear constraint matrix A_con for z = U - U_star:
%   Rows 1 .. 2*N_p         : amplitude bounds (k=0 merged with rate bound)
%   Rows 2*N_p+1 .. 4*N_p-2 : inter-step rate bounds u_k - u_{k-1}
A_con = zeros(n_con, n_var);
A_con(1:n_var, 1:n_var) = eye(n_var);
for k = 1:(N_p - 1)
    r_idx  = n_var + (((k - 1) * nu + 1):(k * nu));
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

% Block-diagonal R_bar
R_bar_diag = repmat(diag(R), N_p, 1);
R_bar = diag(R_bar_diag);
U_star_mat = repmat(u_star, 1, N_p);
U_star_vec = U_star_mat(:);

% QP solver options (25 ADMM iters before immediate Mehrotra IPM completion
% preserves <1e-9 constraint accuracy while cutting active-bound latency).
% Preserve caller-specified qp_opts.solver_backend (e.g. 'mathworks_toolbox'
% for Exp 9 quadprog inner-QP audit) instead of unconditionally overwriting.
qp_opts = get_opt(opts, 'qp_opts', struct());
if ~isfield(qp_opts, 'solver_backend') || isempty(qp_opts.solver_backend)
    qp_opts.solver_backend = 'base_matlab';
else
    qp_opts.solver_backend = lower(char(qp_opts.solver_backend));
end
if ~isfield(qp_opts, 'eps_abs'), qp_opts.eps_abs = 1e-6; end
if ~isfield(qp_opts, 'eps_rel'), qp_opts.eps_rel = 1e-8; end
if ~isfield(qp_opts, 'max_iter'), qp_opts.max_iter = 25; end
if ~isfield(qp_opts, 'polish'), qp_opts.polish = true; end

% Pack configuration
cfg = struct();
cfg.controller_id = 'NMPC';
cfg.solver_backend = backend;
cfg.qp_solver_backend = qp_opts.solver_backend;
cfg.N_p = N_p;
cfg.Ts = Ts;
cfg.R_star = R_star;
cfg.nx = nx;
cfg.nu = nu;
cfg.n_var = n_var;
cfg.n_con = n_con;
cfg.Q5 = Q5;
cfg.R = R;
cfg.P5 = P5;
cfg.P_scale = P_scale;
cfg.K5 = K5;
cfg.R_bar = R_bar;
cfg.R_bar_diag = R_bar_diag;
cfg.x5_star = x5_star;
cfg.u_star = u_star;
cfg.beta_star = beta_star;
cfg.r_star = r_star;
cfg.U_star_mat = U_star_mat;
cfg.U_star_vec = U_star_vec;
cfg.u_min = u_min;
cfg.u_max = u_max;
cfg.du_max_step = du_max_step;
cfg.A_con = A_con;
cfg.l_base = l_base;
cfg.u_base = u_base;
cfg.params = params;
cfg.qp_opts = qp_opts;

% Adaptive RTI / SQP parameters (strictly aligned cost; no heuristic overrides)
cfg.max_sqp_iters     = round(double(get_opt(opts, 'max_sqp_iters', 4)));
cfg.mid_sqp_iters     = round(double(get_opt(opts, 'mid_sqp_iters', 2)));
cfg.rti_err_thresh    = double(get_opt(opts, 'rti_err_thresh', 0.50));
cfg.large_err_thresh  = double(get_opt(opts, 'large_err_thresh', 2.0));
cfg.lm_init           = double(get_opt(opts, 'lm_init', 1e-4));
cfg.lm_min            = double(get_opt(opts, 'lm_min', 0.0));
cfg.lm_max            = double(get_opt(opts, 'lm_max', 1e3));
cfg.sqp_step_tol      = double(get_opt(opts, 'sqp_step_tol', 2e-3));
cfg.sqp_cost_rel_tol  = double(get_opt(opts, 'sqp_cost_rel_tol', 1e-3));
cfg.force_fallback    = logical(get_opt(opts, 'force_fallback', false));

ctrl_state = struct( ...
    'X_prev', repmat(x5_star, 1, N_p + 1), ...
    'U_prev', U_star_mat, ...
    'y_prev', zeros(n_con, 1), ...
    'has_warm', false, ...
    'step_count', 0, ...
    'sqp_iters_hist', zeros(1024, 1));

ctrl_fn = @(x5, u_prev, t, cs) nmpc_step(x5, u_prev, t, cs, cfg);
end

% =========================================================================
% Online 50 Hz RTI / Adaptive Gauss-Newton SQP Step (Pure Numeric)
% =========================================================================
function [u_cmd, ctrl_state, info] = nmpc_step(x5, u_prev, ~, ctrl_state, cfg)
x0 = double(x5(:));
x0(5) = atan2(sin(x0(5)), cos(x0(5)));
u_prev = double(u_prev(:));

% Clamp u_prev into physical amplitude box to guarantee k=0 feasibility
u_prev_feas = min(max(u_prev, cfg.u_min), cfg.u_max);
du_prev = u_prev_feas - cfg.u_star;

% Update k=0 merged amplitude + rate bounds on z = U - U_star
l_vec = cfg.l_base;
u_vec = cfg.u_base;
l_vec(1:2) = max(l_vec(1:2), du_prev - cfg.du_max_step);
u_vec(1:2) = min(u_vec(1:2), du_prev + cfg.du_max_step);

% State deviation from nominal drift equilibrium
dx0_eq = x0 - cfg.x5_star;
dx0_eq(5) = atan2(sin(dx0_eq(5)), cos(dx0_eq(5)));
err_norm = sqrt((dx0_eq(1) / 1.0)^2 + (dx0_eq(2) / 0.5)^2 + ...
                (dx0_eq(3) / 0.15)^2 + (dx0_eq(4) / 0.5)^2 + (dx0_eq(5) / 0.08)^2);

% Check forced fallback test hook
if cfg.force_fallback
    [u_cmd, ctrl_state, info] = trigger_fallback(dx0_eq, u_prev_feas, ctrl_state, cfg, 0, 0);
    return;
end

N_p = cfg.N_p;
has_warm = isstruct(ctrl_state) && isfield(ctrl_state, 'has_warm') && ctrl_state.has_warm;

% Shifted dual warm-start for solve_qp_base
y_warm = zeros(cfg.n_con, 1);
if has_warm && isfield(ctrl_state, 'y_prev') && numel(ctrl_state.y_prev) == cfg.n_con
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
        y_warm = [y_amp_s; y_rt_s];
    else
        y_warm = y_amp_s;
    end
end

% -------------------------------------------------------------------------
% Adaptive RTI / SQP Mode Selection
% -------------------------------------------------------------------------
use_fast_rti = has_warm && (err_norm < cfg.rti_err_thresh);

if use_fast_rti
    % True multiple-shooting RTI: linearize around shifted (X_prev, U_prev)
    % with explicit defects d_k = f_disc(x_bar_k, u_bar_k) - x_bar_{k+1}.
    U_bar = [ctrl_state.U_prev(:, 2:end), ctrl_state.U_prev(:, end)];
    U_bar = project_feasible_U(U_bar, u_prev_feas, cfg);
    X_bar = [ctrl_state.X_prev(:, 2:end), ...
        nmpc_disc_step(ctrl_state.X_prev(:, end), U_bar(:, end), cfg.Ts, cfg.R_star)];
    n_sqp_max = 1;
    lm_reg = 0.0;
    J_bar = inf;
else
    % Select lower-cost feasible initial trajectory between LQR-5D rollout
    % and shifted previous NMPC warm-start under exact nonlinear NMPC cost J.
    [X_bar, U_bar, J_bar] = select_initial_trajectory(x0, u_prev_feas, has_warm, ctrl_state, cfg);
    if ~has_warm || err_norm >= cfg.large_err_thresh
        n_sqp_max = cfg.max_sqp_iters;
    else
        n_sqp_max = cfg.mid_sqp_iters;
    end
    if err_norm < 0.6
        lm_reg = 0.0;
    else
        lm_reg = cfg.lm_init;
    end
end

% Tighter stopping tolerance on cold small perturbations for exact LQR parity
step_tol_eff = cfg.sqp_step_tol;
if err_norm < 0.5
    step_tol_eff = min(step_tol_eff, 1e-5);
end

% -------------------------------------------------------------------------
% Gauss-Newton SQP Loop
% -------------------------------------------------------------------------
sqp_iters = 0;
qp_iters_total = 0;
qp_calls_total = 0;
qp_strict_converged_calls = 0;
qp_feasible_maxiter_calls = 0;
qp_failed_calls = 0;
sqp_retry_count = 0;
last_qp_status = 0;
last_accepted_qp_status = -1;
last_qp_viol = 0.0;
last_qp_backend = cfg.qp_solver_backend;
last_y = y_warm;
defect_norm = 0.0;
step_norm = 0.0;
any_qp_ok = false;

for it = 1:n_sqp_max
    sqp_iters = it;

    % 1) Linearize along (X_bar, U_bar) via exact variational RK4 & condense
    [H, f_vec, d_norm, ok_lin] = assemble_condensed_qp(x0, X_bar, U_bar, lm_reg, cfg);
    defect_norm = d_norm;

    if ~ok_lin
        sqp_retry_count = sqp_retry_count + 1;
        [X_bar, U_bar, J_bar] = rollout_lqr_candidate(x0, u_prev_feas, cfg);
        lm_reg = min(cfg.lm_max, max(1e-2, 10.0 * lm_reg));
        [H, f_vec, d_norm, ok_lin] = assemble_condensed_qp(x0, X_bar, U_bar, lm_reg, cfg);
        defect_norm = d_norm;
        if ~ok_lin
            break;
        end
    end

    % 2) Conditioning guard on Jacobi-equilibrated Hessian to prevent
    %    singular KKT systems on extreme deep-spinout trajectories
    H = regularize_if_ill_conditioned(H);

    % 3) Solve strictly convex condensed QP via configured QP backend
    w_vec = U_bar(:) - cfg.U_star_vec;
    step_qp_opts = cfg.qp_opts;
    step_qp_opts.z0 = w_vec;
    step_qp_opts.y0 = last_y;

    [z_opt, qp_info] = safe_solve_qp(H, f_vec, cfg.A_con, l_vec, u_vec, step_qp_opts);
    qp_calls_total = qp_calls_total + 1;
    qp_iters_total = qp_iters_total + qp_info.iterations;
    last_qp_status = qp_info.status;
    last_qp_viol = qp_info.constraint_viol;
    if isfield(qp_info, 'solver_backend') && ~isempty(qp_info.solver_backend)
        last_qp_backend = char(qp_info.solver_backend);
    end
    if qp_info.status == 0
        qp_strict_converged_calls = qp_strict_converged_calls + 1;
    elseif qp_info.status == 1
        qp_feasible_maxiter_calls = qp_feasible_maxiter_calls + 1;
    else
        qp_failed_calls = qp_failed_calls + 1;
    end

    % Retry once with stronger LM damping if QP failed
    if qp_info.status < 0 || ~all(isfinite(z_opt))
        sqp_retry_count = sqp_retry_count + 1;
        lm_retry = min(cfg.lm_max, max(1e-1, 10.0 * max(lm_reg, 1e-2)));
        [H2, f2, ~, ok2] = assemble_condensed_qp(x0, X_bar, U_bar, lm_retry, cfg);
        if ok2
            H2 = regularize_if_ill_conditioned(H2);
            [z_opt, qp_info] = safe_solve_qp(H2, f2, cfg.A_con, l_vec, u_vec, step_qp_opts);
            qp_calls_total = qp_calls_total + 1;
            qp_iters_total = qp_iters_total + qp_info.iterations;
            last_qp_status = qp_info.status;
            last_qp_viol = qp_info.constraint_viol;
            if isfield(qp_info, 'solver_backend') && ~isempty(qp_info.solver_backend)
                last_qp_backend = char(qp_info.solver_backend);
            end
            if qp_info.status == 0
                qp_strict_converged_calls = qp_strict_converged_calls + 1;
            elseif qp_info.status == 1
                qp_feasible_maxiter_calls = qp_feasible_maxiter_calls + 1;
            else
                qp_failed_calls = qp_failed_calls + 1;
            end
        end
    end

    if qp_info.status < 0 || ~all(isfinite(z_opt))
        break;
    end

    any_qp_ok = true;
    last_accepted_qp_status = qp_info.status;
    last_y = qp_info.y;
    U_qp = cfg.U_star_mat + reshape(z_opt, 2, N_p);
    dU_mat = U_qp - U_bar;
    step_norm = max([max(abs(dU_mat(1, :))) / cfg.params.delta_max, ...
                     max(abs(dU_mat(2, :))) / cfg.params.Fx_r_max_nominal]);

    % 4) Fast RTI acceptance (1 iter near equilibrium)
    if use_fast_rti
        U_bar = U_qp;
        [X_bar, J_bar] = rollout_cost(x0, U_bar, cfg);
        break;
    end

    % 5) Backtracking line search on exact nonlinear NMPC cost J(X, U)
    %    Convex combination of feasible U_bar and U_qp remains strictly feasible.
    accepted = false;
    alphas = [1.0, 0.5, 0.25, 0.125];
    best_a_J = J_bar;
    best_a_X = X_bar;
    best_a_U = U_bar;

    for ia = 1:numel(alphas)
        a = alphas(ia);
        U_try = U_bar + a * dU_mat;
        [X_try, J_try] = rollout_cost(x0, U_try, cfg);
        if isfinite(J_try) && J_try < best_a_J - 1e-10 * max(1.0, abs(J_bar))
            best_a_J = J_try;
            best_a_X = X_try;
            best_a_U = U_try;
            accepted = true;
            break;
        end
    end

    if accepted
        rel_impr = (J_bar - best_a_J) / max(1.0, abs(J_bar));
        X_bar = best_a_X;
        U_bar = best_a_U;
        J_bar = best_a_J;
        if lm_reg > cfg.lm_min
            lm_reg = max(cfg.lm_min, 0.3 * lm_reg);
        end
        if step_norm < step_tol_eff || (err_norm >= 0.5 && rel_impr < cfg.sqp_cost_rel_tol)
            break;
        end
    else
        if step_norm < max(step_tol_eff, 1e-3)
            break;
        end
        lm_reg = min(cfg.lm_max, max(1e-2, 10.0 * max(lm_reg, 1e-4)));
        if lm_reg >= cfg.lm_max
            break;
        end
    end
end

% Deterministic saturated LQR-5D fallback if QP failed completely
if ~any_qp_ok
    [u_cmd, ctrl_state, info] = trigger_fallback(dx0_eq, u_prev_feas, ctrl_state, cfg, sqp_iters, qp_iters_total);
    return;
end

% Extract first control move u_0*
u_cmd = U_bar(:, 1);

if isstruct(ctrl_state)
    ctrl_state.X_prev = X_bar;
    ctrl_state.U_prev = U_bar;
    ctrl_state.y_prev = last_y;
    ctrl_state.has_warm = true;
    ctrl_state.step_count = ctrl_state.step_count + 1;
    if isfield(ctrl_state, 'sqp_iters_hist')
        if ctrl_state.step_count <= numel(ctrl_state.sqp_iters_hist)
            ctrl_state.sqp_iters_hist(ctrl_state.step_count) = sqp_iters;
        else
            ctrl_state.sqp_iters_hist(end + 1, 1) = sqp_iters;
        end
    end
end

% Honest solver status:
%   0 = final QP strictly converged (status==0) and accepted cleanly
%   1 = usable feasible output, but either hit max_iter_feasible (status==1)
%       or kept an earlier SQP iterate after a subsequent QP failed
kept_prior_iter = (last_qp_status < 0);
strict_conv = (last_accepted_qp_status == 0) && (~kept_prior_iter);
if strict_conv
    step_status = 0;
else
    step_status = 1;
end

info = struct( ...
    'status', double(step_status), ...
    'iterations', double(qp_iters_total), ...
    'solver_backend', cfg.solver_backend, ...
    'qp_solver_backend', last_qp_backend, ...
    'fallback_used', false, ...
    'qp_strict_converged', logical(strict_conv), ...
    'qp_feasible_maxiter', logical((last_accepted_qp_status == 1) || (qp_feasible_maxiter_calls > 0)), ...
    'sqp_retry_used', logical(sqp_retry_count > 0), ...
    'sqp_kept_prior_iter', logical(kept_prior_iter), ...
    'qp_calls', double(qp_calls_total), ...
    'qp_strict_converged_calls', double(qp_strict_converged_calls), ...
    'qp_feasible_maxiter_calls', double(qp_feasible_maxiter_calls), ...
    'sqp_iters', double(sqp_iters), ...
    'qp_iters', double(qp_iters_total), ...
    'qp_constraint_viol', double(last_qp_viol), ...
    'cost', double(J_bar), ...
    'defect_norm', double(defect_norm), ...
    'step_norm', double(step_norm));
end

% =========================================================================
% Condensed Multiple-Shooting Gauss-Newton QP Assembly
% =========================================================================
function [H, f_vec, defect_norm, ok] = assemble_condensed_qp(x0, X_bar, U_bar, lm_reg, cfg)
N_p = cfg.N_p;
nx  = cfg.nx;
nu  = cfg.nu;
n_var = cfg.n_var;
Ts = cfg.Ts;
R_star = cfg.R_star;

G = zeros(nx * N_p, n_var);
e_vec = zeros(nx * N_p, 1);

% Initial state defect (0 after rollout; nonzero in multiple-shooting RTI)
c_cur = x0 - X_bar(:, 1);
c_cur(5) = atan2(sin(c_cur(5)), cos(c_cur(5)));
defect_norm = norm(c_cur, inf);

ok = true;
for k = 1:N_p
    [x_hat, Ak, Bk] = nmpc_disc_step_jac(X_bar(:, k), U_bar(:, k), Ts, R_star);
    if ~all(isfinite(x_hat)) || ~all(isfinite(Ak(:))) || ~all(isfinite(Bk(:)))
        ok = false;
        H = []; f_vec = [];
        return;
    end

    dk = x_hat - X_bar(:, k + 1);
    dk(5) = atan2(sin(dk(5)), cos(dk(5)));
    defect_norm = max(defect_norm, norm(dk, inf));

    c_cur = Ak * c_cur + dk;

    r_idx = ((k - 1) * nx + 1):(k * nx);
    if k > 1
        prev_r = ((k - 2) * nx + 1):((k - 1) * nx);
        prev_c = 1:((k - 1) * nu);
        G(r_idx, prev_c) = Ak * G(prev_r, prev_c);
    end
    G(r_idx, ((k - 1) * nu + 1):(k * nu)) = Bk;

    ek = (X_bar(:, k + 1) + c_cur) - cfg.x5_star;
    ek(5) = atan2(sin(ek(5)), cos(ek(5)));
    e_vec(r_idx) = ek;
end

% Apply block-diagonal Q_bar = blkdiag(Q5, ..., Q5, P5)
QG = zeros(size(G));
Qe0 = zeros(nx * N_p, 1);

w_vec = U_bar(:) - cfg.U_star_vec;
e0_vec = e_vec - G * w_vec;

Q5 = cfg.Q5;
P5 = cfg.P5;
for k = 1:(N_p - 1)
    r_idx = ((k - 1) * nx + 1):(k * nx);
    QG(r_idx, :) = Q5 * G(r_idx, :);
    Qe0(r_idx)   = Q5 * e0_vec(r_idx);
end
r_last = ((N_p - 1) * nx + 1):(N_p * nx);
QG(r_last, :) = P5 * G(r_last, :);
Qe0(r_last)   = P5 * e0_vec(r_last);

% Gauss-Newton Hessian and gradient in z = U - U_star
H = 2.0 * (G.' * QG + (1.0 + lm_reg) * cfg.R_bar);
H = 0.5 * (H + H.');
f_vec = 2.0 * (G.' * Qe0 - lm_reg * (cfg.R_bar_diag .* w_vec));

if ~all(isfinite(H(:))) || ~all(isfinite(f_vec))
    ok = false;
end
end

function H = regularize_if_ill_conditioned(H)
% Ensure Jacobi-equilibrated Hessian stays well-conditioned for Mehrotra IPM
d_diag = max(diag(H), 1e-15);
d = 1.0 ./ sqrt(d_diag);
H_s = (d .* H) .* (d.');
rc = rcond(H_s);
if ~isfinite(rc) || rc < 1e-10
    % Scale-invariant diagonal loading on original H
    load_fac = 1e-6;
    if ~isfinite(rc) || rc < 1e-13
        load_fac = 1e-4;
    end
    H = H + diag(load_fac * d_diag);
    H = 0.5 * (H + H.');
end
end

% =========================================================================
% Initial Trajectory Selection (Pure Exact NMPC Cost Comparison)
% =========================================================================
function [X_best, U_best, J_best] = select_initial_trajectory(x0, u_prev_feas, has_warm, ctrl_state, cfg)
% Candidate 1: Closed-loop saturated LQR-5D nonlinear rollout
[X_best, U_best, J_best] = rollout_lqr_candidate(x0, u_prev_feas, cfg);

% Candidate 2: Shifted warm-start from previous NMPC step
if has_warm
    U_w = [ctrl_state.U_prev(:, 2:end), ctrl_state.U_prev(:, end)];
    U_w = project_feasible_U(U_w, u_prev_feas, cfg);
    [X_w, J_w] = rollout_cost(x0, U_w, cfg);
    if J_w < J_best
        X_best = X_w; U_best = U_w; J_best = J_w;
    end
end
end

function [X, U, J] = rollout_lqr_candidate(x0, u_prev_feas, cfg)
N_p = cfg.N_p;
X = zeros(5, N_p + 1);
U = zeros(2, N_p);
X(:, 1) = x0;
u_p = u_prev_feas;
for k = 1:N_p
    dx = X(:, k) - cfg.x5_star;
    dx(5) = atan2(sin(dx(5)), cos(dx(5)));
    u_raw = cfg.u_star - cfg.K5 * dx;
    u_k = min(max(u_raw, max(cfg.u_min, u_p - cfg.du_max_step)), ...
                         min(cfg.u_max, u_p + cfg.du_max_step));
    U(:, k) = u_k;
    u_p = u_k;
    X(:, k + 1) = nmpc_disc_step(X(:, k), u_k, cfg.Ts, cfg.R_star);
end
J = eval_traj_cost(X, U, cfg);
end

function [X, J] = rollout_cost(x0, U, cfg)
N_p = cfg.N_p;
X = zeros(5, N_p + 1);
X(:, 1) = x0;
for k = 1:N_p
    xk1 = nmpc_disc_step(X(:, k), U(:, k), cfg.Ts, cfg.R_star);
    if ~all(isfinite(xk1)) || xk1(1) < 0.2 || abs(cfg.R_star + xk1(4)) < 1.0
        X(:, (k+1):end) = NaN;
        J = inf;
        return;
    end
    X(:, k + 1) = xk1;
end
J = eval_traj_cost(X, U, cfg);
end

function J = eval_traj_cost(X, U, cfg)
if ~all(isfinite(X(:))) || ~all(isfinite(U(:)))
    J = inf;
    return;
end
N_p = cfg.N_p;
Q5 = cfg.Q5;
P5 = cfg.P5;
R = cfg.R;
x_star = cfg.x5_star;
u_star = cfg.u_star;

J = 0.0;
for k = 1:N_p
    du = U(:, k) - u_star;
    J = J + du.' * (R * du);

    dx = X(:, k + 1) - x_star;
    dx(5) = atan2(sin(dx(5)), cos(dx(5)));
    if k < N_p
        J = J + dx.' * (Q5 * dx);
    else
        J = J + dx.' * (P5 * dx);
    end
end
end

function U_feas = project_feasible_U(U_raw, u_prev_feas, cfg)
N_p = cfg.N_p;
U_feas = zeros(2, N_p);
u_p = u_prev_feas;
for k = 1:N_p
    uk = min(max(U_raw(:, k), max(cfg.u_min, u_p - cfg.du_max_step)), ...
                              min(cfg.u_max, u_p + cfg.du_max_step));
    U_feas(:, k) = uk;
    u_p = uk;
end
end

function [z_opt, qp_info] = safe_solve_qp(H, f_vec, A_con, l_vec, u_vec, qp_opts)
if isfield(qp_opts, 'solver_backend') && strcmpi(char(qp_opts.solver_backend), 'mathworks_toolbox')
    % Propagate toolbox errors directly instead of silently masking them
    [z_opt, qp_info] = solve_qp_base(H, f_vec, A_con, l_vec, u_vec, qp_opts);
    return;
end
try
    [z_opt, qp_info] = solve_qp_base(H, f_vec, A_con, l_vec, u_vec, qp_opts);
catch
    z_opt = nan(size(f_vec));
    qp_info = struct('status', -1, 'iterations', 0, 'primal_res', inf, ...
        'dual_res', inf, 'constraint_viol', inf, 'y', zeros(size(l_vec)), ...
        'solver_backend', char(get_opt(qp_opts, 'solver_backend', 'base_matlab')), ...
        'fallback_used', true);
end
end

function [u_cmd, ctrl_state, info] = trigger_fallback(dx0_eq, u_prev_feas, ctrl_state, cfg, sqp_iters, qp_iters)
u_lqr_raw = cfg.u_star - cfg.K5 * dx0_eq;
u_cmd = apply_actuator_limits(u_lqr_raw, u_prev_feas, cfg.params, cfg.Ts);
if isstruct(ctrl_state)
    ctrl_state.has_warm = false;
    ctrl_state.step_count = ctrl_state.step_count + 1;
    if isfield(ctrl_state, 'sqp_iters_hist')
        if ctrl_state.step_count <= numel(ctrl_state.sqp_iters_hist)
            ctrl_state.sqp_iters_hist(ctrl_state.step_count) = sqp_iters;
        else
            ctrl_state.sqp_iters_hist(end + 1, 1) = sqp_iters;
        end
    end
end
info = struct( ...
    'status', -1, ...
    'iterations', double(qp_iters), ...
    'solver_backend', cfg.solver_backend, ...
    'qp_solver_backend', cfg.qp_solver_backend, ...
    'fallback_used', true, ...
    'qp_strict_converged', false, ...
    'qp_feasible_maxiter', false, ...
    'sqp_retry_used', true, ...
    'sqp_kept_prior_iter', false, ...
    'qp_calls', 0, ...
    'qp_strict_converged_calls', 0, ...
    'qp_feasible_maxiter_calls', 0, ...
    'sqp_iters', double(sqp_iters), ...
    'qp_iters', double(qp_iters), ...
    'qp_constraint_viol', inf, ...
    'cost', NaN, ...
    'defect_norm', NaN, ...
    'step_norm', NaN);
end

function val = get_opt(opts, field, default_val)
if isfield(opts, field) && ~isempty(opts.(field))
    val = opts.(field);
else
    val = default_val;
end
end
