function sim = run_closed_loop_sim(x0, ctrl_fn, ctrl_state, params, opts)
%RUN_CLOSED_LOOP_SIM Unified 500 Hz RK4 / 50 Hz ZOH closed-loop simulation engine.
%
%   sim = run_closed_loop_sim(x0, ctrl_fn, ctrl_state, params, opts)
%
% Standard controller handle signature (shared by LQR-3D, LQR-5D, Linear MPC,
% NMPC, and exported RL policies):
%   [u_cmd, ctrl_state, info] = ctrl_fn(x5, u_prev, t, ctrl_state)
% where:
%   x5     = [vx; vy; r; e_r; e_chi]            (5x1 double, SI)
%   u_prev = [delta_applied_prev; Fx_r_applied_prev] (2x1 double, SI)
%   t      = current simulation time [s]
%   info   = struct with optional fields:
%              .status          (0=ok, 1=max_iter_feasible, <0=infeasible/fallback)
%              .iterations      (solver iteration count)
%              .solver_backend  ('base_matlab' | 'mathworks_toolbox' | 'pytorch_exported')
%              .fallback_used   (logical)
%              .fatal           (optional logical; terminates run as solver_failure)
%
% Integrates full 8D state [vx, vy, r, X, Y, psi, e_r, e_chi] at 500 Hz
% (dt_sim = 0.002 s, RK4) with 50 Hz ZOH control (Ts_ctrl = 0.02 s, 10 substeps)
% and enforces models/apply_actuator_limits.m strictly between u_cmd and Plant.
%
% Inputs:
%   x0         - Initial 5D [vx;vy;r;e_r;e_chi] or 8D [vx;vy;r;X;Y;psi;e_r;e_chi]
%   ctrl_fn    - Controller function handle
%   ctrl_state - Initial controller state (can be struct() or [])
%   params     - Optional struct from load_vehicle_params()
%   opts       - Optional struct:
%                  .dt_sim                 (default: 0.002 s from test_protocol.json)
%                  .Ts_ctrl                (default: 0.02 s)
%                  .T_sim                  (default: 20.0 s)
%                  .R_star                 (default: 25.0 m)
%                  .center                 (default: [0; 0])
%                  .theta0                 (default: 0.0 rad, used if x0 is 5D)
%                  .u_init                 (default: [0; 0], initial u_prev before step 1)
%                  .mu_scale               (scalar, [mu_f, mu_r], @(t), or vector; default: 1.0)
%                  .mu_patch               (optional struct: t_start_s, t_end_s, mu_scale_drop, mu_scale_nominal)
%                  .mu_axle_patch          (optional struct for Exp 6C per-axle pothole drop:
%                                           front_drop_s [t0,t1], rear_drop_s [t0,t1],
%                                           mu_scale_drop_f, mu_scale_drop_r, mu_scale_nominal)
%                  .impulse                (optional struct/array: t_s, d_beta_rad or d_beta_deg, d_r_rad_s)
%                  .enforce_termination    (default: true)
%                  .enforce_er_termination (default: true; set false only for LQR-3D drift visualization)
%                  .beta_max_rad           (default: deg2rad(70))
%                  .e_r_max_m              (default: 6.0 m)
%                  .vx_min_m_s             (default: 2.0 m/s)
%                  .warmup_calls           (default: 0; un-timed calls before loop)
%                  .apply_limits           (default: true)
%                  .record_high_rate       (default: false; saves 500 Hz x_500hz/t_500hz)

root = fileparts(fileparts(mfilename('fullpath')));
if nargin < 4 || isempty(params)
    params = load_vehicle_params(fullfile(root, 'config', 'vehicle_params.json'));
end
if nargin < 5 || isempty(opts)
    opts = struct();
end

proto = jsondecode(fileread(fullfile(root, 'config', 'test_protocol.json')));

dt_sim  = double(get_opt(opts, 'dt_sim', proto.simulation.dt_sim));
Ts_ctrl = double(get_opt(opts, 'Ts_ctrl', proto.simulation.Ts_ctrl));
T_sim   = double(get_opt(opts, 'T_sim', proto.simulation.T_sim));
R_star  = double(get_opt(opts, 'R_star', proto.skidpad.R_star));
center  = double(get_opt(opts, 'center', proto.skidpad.center_m(:)));
theta0  = double(get_opt(opts, 'theta0', 0.0));
u_init  = double(get_opt(opts, 'u_init', [0.0; 0.0]));
u_init  = u_init(:);

enforce_termination = logical(get_opt(opts, 'enforce_termination', true));
enforce_er_termination = logical(get_opt(opts, 'enforce_er_termination', true));
beta_max_rad = double(get_opt(opts, 'beta_max_rad', proto.termination.beta_max_rad));
e_r_max_m    = double(get_opt(opts, 'e_r_max_m', proto.termination.e_r_max_m));
vx_min_m_s   = double(get_opt(opts, 'vx_min_m_s', proto.termination.vx_min_m_s));
warmup_calls = round(double(get_opt(opts, 'warmup_calls', 0)));
apply_limits = logical(get_opt(opts, 'apply_limits', true));
record_high_rate = logical(get_opt(opts, 'record_high_rate', false));

% Validate timing ratios
substeps = round(Ts_ctrl / dt_sim);
assert(abs(substeps * dt_sim - Ts_ctrl) < 1e-12 && substeps >= 1, ...
    'run_closed_loop_sim:StepMismatch', 'Ts_ctrl must be an integer multiple of dt_sim.');
N_ctrl = round(T_sim / Ts_ctrl);
assert(abs(N_ctrl * Ts_ctrl - T_sim) < 1e-9 && N_ctrl >= 1, ...
    'run_closed_loop_sim:HorizonMismatch', 'T_sim must be an integer multiple of Ts_ctrl.');
N_sim = N_ctrl * substeps;

% Build initial 8D state [vx; vy; r; X; Y; psi; e_r; e_chi]
x0 = double(x0(:));
if numel(x0) == 5
    x3_0 = x0(1:3);
    err_0 = [x0(4); polar_error_kinematics('wrap_angle', x0(5))];
    pose_0 = polar_error_kinematics('polar_to_global', err_0, x3_0, R_star, theta0, center);
    x = [x3_0; pose_0; err_0];
elseif numel(x0) == 8
    x = x0;
    x(8) = polar_error_kinematics('wrap_angle', x(8));
else
    error('run_closed_loop_sim:InvalidInitialState', ...
        'x0 must have length 5 ([vx,vy,r,e_r,e_chi]) or 8 ([vx,vy,r,X,Y,psi,e_r,e_chi]).');
end

% Configure friction profile (supports scalar, [mu_f,mu_r], @(t), vector, Exp 6B mu_patch, or Exp 6C mu_axle_patch)
disturbance_time_s = NaN;
if isfield(opts, 'mu_axle_patch') && ~isempty(opts.mu_axle_patch)
    ap = opts.mu_axle_patch;
    f_win = double(get_opt(ap, 'front_drop_s', []));
    r_win = double(get_opt(ap, 'rear_drop_s', []));
    mu_df = double(get_opt(ap, 'mu_scale_drop_f', 1.0));
    mu_dr = double(get_opt(ap, 'mu_scale_drop_r', 1.0));
    mu_nom = double(get_opt(ap, 'mu_scale_nominal', 1.0));
    mu_spec = @(t_q) mu_axle_patch_eval(t_q, f_win, r_win, mu_df, mu_dr, mu_nom);
    t_starts = [];
    if numel(f_win) == 2, t_starts(end+1) = f_win(1); end %#ok<AGROW>
    if numel(r_win) == 2, t_starts(end+1) = r_win(1); end %#ok<AGROW>
    if ~isempty(t_starts), disturbance_time_s = min(t_starts); end
elseif isfield(opts, 'mu_patch') && ~isempty(opts.mu_patch)
    mp = opts.mu_patch;
    t_ps = double(mp.t_start_s);
    t_pe = double(mp.t_end_s);
    mu_drop = double(mp.mu_scale_drop);
    mu_nom  = double(get_opt(mp, 'mu_scale_nominal', 1.0));
    mu_spec = @(t_q) mu_patch_eval(t_q, t_ps, t_pe, mu_drop, mu_nom);
    disturbance_time_s = t_ps;
else
    mu_spec = get_opt(opts, 'mu_scale', 1.0);
end

% Configure mid-run impulse events (Exp 5B)
impulses = normalize_impulses(opts);
impulse_fired = false(numel(impulses), 1);
if ~isempty(impulses)
    disturbance_time_s = min([impulses.t_s]);
end

% Optional JIT warmup calls (excluded from compute-time statistics)
if warmup_calls > 0
    x5_w = [x(1:3); x(7:8)];
    cs_w = ctrl_state;
    for w = 1:warmup_calls
        [~, cs_w, ~] = ctrl_fn(x5_w, u_init, 0.0, cs_w);
    end
end

% Preallocate 50 Hz trajectory storage (N_ctrl + 1 samples: t = 0 .. T_sim)
M = N_ctrl + 1;
t_hist = (0:N_ctrl)' * Ts_ctrl;
X_hist = zeros(M, 8);
V_hist = zeros(M, 1);
beta_hist = zeros(M, 1);

delta_cmd_hist = zeros(M, 1);
delta_app_hist = zeros(M, 1);
Fx_cmd_hist    = zeros(M, 1);
Fx_app_hist    = zeros(M, 1);
Fx_eff_hist    = zeros(M, 1);

alpha_f_hist = zeros(M, 1);
alpha_r_hist = zeros(M, 1);
Fy_f_hist    = zeros(M, 1);
Fy_r_hist    = zeros(M, 1);
Fy_r_cap_hist = zeros(M, 1);
mu_hist       = zeros(M, 1);
mu_f_hist     = zeros(M, 1);
mu_r_hist     = zeros(M, 1);
out_f_hist    = false(M, 1);
out_r_hist   = false(M, 1);

sat_delta_amp  = false(M, 1);
sat_delta_rate = false(M, 1);
sat_Fx_amp     = false(M, 1);
sat_Fx_rate    = false(M, 1);

solver_status_hist      = zeros(M, 1);
solver_iters_hist       = zeros(M, 1);
fallback_used_hist      = false(M, 1);
qp_strict_conv_hist     = true(M, 1);
qp_maxiter_feas_hist    = false(M, 1);
sqp_retry_hist          = false(M, 1);
sqp_kept_prior_hist     = false(M, 1);
step_compute_ms_hist    = zeros(M, 1);

if record_high_rate
    t_500 = (0:N_sim)' * dt_sim;
    X_500 = zeros(N_sim + 1, 8);
    X_500(1, :) = x.';
end

% Main 50 Hz control / 500 Hz RK4 simulation loop
u_prev = u_init;
last_status = 0;
solver_backend = 'base_matlab';
qp_solver_backend = '';
terminated_early = false;
termination_reason = 'none';
termination_time_s = NaN;
substep_terminated = false;
substep_violation_detected = false;
substep_violation_reason = 'none';
substep_violation_time_s = NaN;
er_limit_exceeded = false;
er_limit_first_time_s = NaN;
last_sample_idx = M;
n_ctrl_exec = 0;
impulse_log = struct('t_s', {}, 'd_beta_rad', {}, 'd_r_rad_s', {}, ...
    'x_pre', {}, 'x_post', {});

for k = 1:M
    t_k = t_hist(k);

    % 1) Mid-run state impulse injection (before logging & control at t = t_impulse)
    for m_imp = 1:numel(impulses)
        if ~impulse_fired(m_imp) && abs(t_k - impulses(m_imp).t_s) <= 0.5 * dt_sim
            x_pre = x;
            x = inject_state_impulse(x, impulses(m_imp), R_star, center);
            impulse_fired(m_imp) = true;
            impulse_log(end + 1) = struct( ... %#ok<AGROW>
                't_s', t_k, ...
                'd_beta_rad', impulses(m_imp).d_beta_rad, ...
                'd_r_rad_s', impulses(m_imp).d_r_rad_s, ...
                'x_pre', x_pre, ...
                'x_post', x);
        end
    end

    % Keep e_chi wrapped cleanly in (-pi, pi]
    if isfinite(x(8))
        x(8) = polar_error_kinematics('wrap_angle', x(8));
    end

    mu_k = eval_mu(mu_spec, t_k, min(k, N_ctrl), min((k - 1) * substeps + 1, N_sim), N_ctrl, N_sim);
    V_k = hypot(x(1), x(2));
    beta_k = atan2(x(2), x(1));

    % Record e_r excursion even if enforce_er_termination == false
    if isfinite(x(7)) && abs(x(7)) > e_r_max_m && ~er_limit_exceeded
        er_limit_exceeded = true;
        er_limit_first_time_s = t_k;
    end

    % 2) Check termination limits at every 50 Hz control step (and terminal time)
    [stop_now, stop_reason] = check_step_termination( ...
        x, beta_k, enforce_termination, enforce_er_termination, ...
        beta_max_rad, e_r_max_m, vx_min_m_s);

    if stop_now
        terminated_early = true;
        termination_reason = stop_reason;
        termination_time_s = t_k;
        last_sample_idx = k;

        [~, diag_k] = safe_vehicle_diag(x(1:3), u_prev, params, mu_k);
        X_hist(k, :) = x.';
        V_hist(k) = V_k;
        beta_hist(k) = beta_k;
        delta_cmd_hist(k) = u_prev(1);
        delta_app_hist(k) = u_prev(1);
        Fx_cmd_hist(k) = u_prev(2);
        Fx_app_hist(k) = u_prev(2);
        Fx_eff_hist(k) = diag_k.Fx_r_eff;
        alpha_f_hist(k) = diag_k.alpha_f;
        alpha_r_hist(k) = diag_k.alpha_r;
        Fy_f_hist(k) = diag_k.Fy_f;
        Fy_r_hist(k) = diag_k.Fy_r;
        Fy_r_cap_hist(k) = diag_k.Fy_r_cap;
        [mu_s_k, mu_f_k, mu_r_k] = split_mu_log(mu_k);
        mu_hist(k) = mu_s_k;
        mu_f_hist(k) = mu_f_k;
        mu_r_hist(k) = mu_r_k;
        out_f_hist(k) = diag_k.alpha_f_out_of_domain;
        out_r_hist(k) = diag_k.alpha_r_out_of_domain;
        solver_status_hist(k) = last_status;
        step_compute_ms_hist(k) = 0.0;
        break;
    end

    % 3) Final timestamp t = T_sim: log terminal state without extra control step
    if k == M
        [~, diag_k] = vehicle_dynamics(x(1:3), u_prev, params, mu_k);
        X_hist(k, :) = x.';
        V_hist(k) = diag_k.V;
        beta_hist(k) = diag_k.beta;
        delta_cmd_hist(k) = u_prev(1);
        delta_app_hist(k) = u_prev(1);
        Fx_cmd_hist(k) = u_prev(2);
        Fx_app_hist(k) = u_prev(2);
        Fx_eff_hist(k) = diag_k.Fx_r_eff;
        alpha_f_hist(k) = diag_k.alpha_f;
        alpha_r_hist(k) = diag_k.alpha_r;
        Fy_f_hist(k) = diag_k.Fy_f;
        Fy_r_hist(k) = diag_k.Fy_r;
        Fy_r_cap_hist(k) = diag_k.Fy_r_cap;
        [mu_s_k, mu_f_k, mu_r_k] = split_mu_log(mu_k);
        mu_hist(k) = mu_s_k;
        mu_f_hist(k) = mu_f_k;
        mu_r_hist(k) = mu_r_k;
        out_f_hist(k) = diag_k.alpha_f_out_of_domain;
        out_r_hist(k) = diag_k.alpha_r_out_of_domain;
        solver_status_hist(k) = last_status;
        step_compute_ms_hist(k) = 0.0;
        break;
    end

    % 4) Invoke 50 Hz controller and time every call with tic/toc
    x5 = [x(1); x(2); x(3); x(7); x(8)];
    ctrl_failed = false;
    cinfo = struct();
    t_tic = tic;
    try
        [u_cmd, ctrl_state, cinfo] = ctrl_fn(x5, u_prev, t_k, ctrl_state);
    catch
        ctrl_failed = true;
        u_cmd = [NaN; NaN];
    end
    elapsed_ms = toc(t_tic) * 1e3;

    % Parse controller telemetry
    status_k = 0;
    iters_k = 0;
    fb_k = false;
    strict_k = true;
    maxiter_k = false;
    retry_k = false;
    kept_prior_k = false;
    fatal_k = ctrl_failed;
    if isstruct(cinfo)
        if isfield(cinfo, 'status') && ~isempty(cinfo.status)
            status_k = double(cinfo.status);
        end
        if isfield(cinfo, 'iterations') && ~isempty(cinfo.iterations)
            iters_k = double(cinfo.iterations);
        end
        if isfield(cinfo, 'fallback_used') && ~isempty(cinfo.fallback_used)
            fb_k = logical(cinfo.fallback_used);
        end
        if isfield(cinfo, 'solver_backend') && ~isempty(cinfo.solver_backend)
            solver_backend = char(cinfo.solver_backend);
        end
        if isfield(cinfo, 'qp_solver_backend') && ~isempty(cinfo.qp_solver_backend)
            qp_solver_backend = char(cinfo.qp_solver_backend);
        end
        if isfield(cinfo, 'qp_strict_converged') && ~isempty(cinfo.qp_strict_converged)
            strict_k = logical(cinfo.qp_strict_converged);
        else
            strict_k = (status_k == 0) && (~fb_k);
        end
        if isfield(cinfo, 'qp_feasible_maxiter') && ~isempty(cinfo.qp_feasible_maxiter)
            maxiter_k = logical(cinfo.qp_feasible_maxiter);
        else
            maxiter_k = (status_k == 1);
        end
        if isfield(cinfo, 'sqp_retry_used') && ~isempty(cinfo.sqp_retry_used)
            retry_k = logical(cinfo.sqp_retry_used);
        end
        if isfield(cinfo, 'sqp_kept_prior_iter') && ~isempty(cinfo.sqp_kept_prior_iter)
            kept_prior_k = logical(cinfo.sqp_kept_prior_iter);
        end
        if isfield(cinfo, 'fatal') && ~isempty(cinfo.fatal) && logical(cinfo.fatal)
            fatal_k = true;
        end
    end
    if ctrl_failed
        status_k = -1;
        strict_k = false;
    end

    u_cmd = double(u_cmd(:));
    if numel(u_cmd) ~= 2 || ~all(isfinite(u_cmd))
        fatal_k = true;
        u_cmd = [NaN; NaN];
    end

    % 5) Enforce unified physical actuator limits strictly between u_cmd and Plant
    if ~fatal_k
        if apply_limits
            [u_app, sat] = apply_actuator_limits(u_cmd, u_prev, params, Ts_ctrl);
        else
            u_app = u_cmd;
            sat = struct('delta_amp_sat', false, 'delta_rate_sat', false, ...
                'Fx_amp_sat', false, 'Fx_rate_sat', false, ...
                'any_sat', false, 'nonfinite', ~all(isfinite(u_app)));
        end
        if sat.nonfinite || ~all(isfinite(u_app))
            fatal_k = true;
        end
    else
        u_app = [NaN; NaN];
        sat = struct('delta_amp_sat', false, 'delta_rate_sat', false, ...
            'Fx_amp_sat', false, 'Fx_rate_sat', false, ...
            'any_sat', false, 'nonfinite', true);
    end

    if fatal_k
        terminated_early = true;
        if ctrl_failed
            termination_reason = 'solver_failure';
        else
            termination_reason = 'nonfinite';
        end
        termination_time_s = t_k;
        last_sample_idx = k;

        [~, diag_k] = safe_vehicle_diag(x(1:3), u_prev, params, mu_k);
        X_hist(k, :) = x.';
        V_hist(k) = V_k;
        beta_hist(k) = beta_k;
        delta_cmd_hist(k) = u_cmd(1);
        delta_app_hist(k) = u_prev(1);
        Fx_cmd_hist(k) = u_cmd(2);
        Fx_app_hist(k) = u_prev(2);
        Fx_eff_hist(k) = diag_k.Fx_r_eff;
        alpha_f_hist(k) = diag_k.alpha_f;
        alpha_r_hist(k) = diag_k.alpha_r;
        Fy_f_hist(k) = diag_k.Fy_f;
        Fy_r_hist(k) = diag_k.Fy_r;
        Fy_r_cap_hist(k) = diag_k.Fy_r_cap;
        [mu_s_k, mu_f_k, mu_r_k] = split_mu_log(mu_k);
        mu_hist(k) = mu_s_k;
        mu_f_hist(k) = mu_f_k;
        mu_r_hist(k) = mu_r_k;
        out_f_hist(k) = diag_k.alpha_f_out_of_domain;
        out_r_hist(k) = diag_k.alpha_r_out_of_domain;
        solver_status_hist(k) = status_k;
        solver_iters_hist(k) = iters_k;
        fallback_used_hist(k) = fb_k;
        step_compute_ms_hist(k) = elapsed_ms;
        n_ctrl_exec = k;
        break;
    end

    % 6) Log 50 Hz sample at t_k with applied control
    [~, diag_k] = vehicle_dynamics(x(1:3), u_app, params, mu_k);
    X_hist(k, :) = x.';
    V_hist(k) = diag_k.V;
    beta_hist(k) = diag_k.beta;
    delta_cmd_hist(k) = u_cmd(1);
    delta_app_hist(k) = u_app(1);
    Fx_cmd_hist(k) = u_cmd(2);
    Fx_app_hist(k) = u_app(2);
    Fx_eff_hist(k) = diag_k.Fx_r_eff;
    alpha_f_hist(k) = diag_k.alpha_f;
    alpha_r_hist(k) = diag_k.alpha_r;
    Fy_f_hist(k) = diag_k.Fy_f;
    Fy_r_hist(k) = diag_k.Fy_r;
    Fy_r_cap_hist(k) = diag_k.Fy_r_cap;
    [mu_s_k, mu_f_k, mu_r_k] = split_mu_log(mu_k);
    mu_hist(k) = mu_s_k;
    mu_f_hist(k) = mu_f_k;
    mu_r_hist(k) = mu_r_k;
    out_f_hist(k) = diag_k.alpha_f_out_of_domain;
    out_r_hist(k) = diag_k.alpha_r_out_of_domain;

    sat_delta_amp(k)  = sat.delta_amp_sat;
    sat_delta_rate(k) = sat.delta_rate_sat;
    sat_Fx_amp(k)     = sat.Fx_amp_sat;
    sat_Fx_rate(k)    = sat.Fx_rate_sat;

    solver_status_hist(k)   = status_k;
    solver_iters_hist(k)    = iters_k;
    fallback_used_hist(k)   = fb_k;
    qp_strict_conv_hist(k)  = strict_k;
    qp_maxiter_feas_hist(k) = maxiter_k;
    sqp_retry_hist(k)       = retry_k;
    sqp_kept_prior_hist(k)  = kept_prior_k;
    step_compute_ms_hist(k) = elapsed_ms;

    n_ctrl_exec = k;
    u_prev = u_app;
    last_status = status_k;

    % 7) Integrate 8D plant over 10 substeps (500 Hz RK4, ZOH u_app)
    %    Protocol v1.4 (#9): enforce termination bounds at EVERY 500 Hz substep!
    break_outer_substep = false;
    for s = 1:substeps
        sub_idx = (k - 1) * substeps + s;
        t_sub = t_k + (s - 1) * dt_sim;
        t_sub_end = t_k + s * dt_sim;
        mu_sub = eval_mu(mu_spec, t_sub, k, sub_idx, N_ctrl, N_sim);
        if abs(R_star + x(7)) < 1e-4
            x(:) = NaN;
        else
            rhs = @(xs) coupled_rhs_8d(xs, u_app, params, mu_sub, R_star);
            x = rk4_step(rhs, x, dt_sim);
        end
        if record_high_rate
            X_500(sub_idx + 1, :) = x.';
        end

        % Record e_r excursion at 500 Hz even in diagnostic mode
        if isfinite(x(7)) && abs(x(7)) > e_r_max_m && ~er_limit_exceeded
            er_limit_exceeded = true;
            er_limit_first_time_s = t_sub_end;
        end

        % Track strict protocol violation at 500 Hz (including diagnostic runs)
        beta_sub = atan2(x(2), x(1));
        [proto_viol_sub, proto_reason_sub] = check_step_termination( ...
            x, beta_sub, true, true, beta_max_rad, e_r_max_m, vx_min_m_s);
        if proto_viol_sub && ~substep_violation_detected
            substep_violation_detected = true;
            substep_violation_reason = proto_reason_sub;
            substep_violation_time_s = t_sub_end;
        end

        % Enforce termination immediately on inter-sample substep violation (s < substeps)
        [stop_sub, stop_reason_sub] = check_step_termination( ...
            x, beta_sub, enforce_termination, enforce_er_termination, ...
            beta_max_rad, e_r_max_m, vx_min_m_s);
        if stop_sub && s < substeps
            terminated_early = true;
            substep_terminated = true;
            termination_reason = stop_reason_sub;
            termination_time_s = t_sub_end;
            last_sample_idx = k + 1;
            t_hist(k + 1) = t_sub_end;

            if isfinite(x(8))
                x(8) = polar_error_kinematics('wrap_angle', x(8));
            end
            [~, diag_sub] = safe_vehicle_diag(x(1:3), u_app, params, mu_sub);
            X_hist(k + 1, :) = x.';
            V_hist(k + 1) = hypot(x(1), x(2));
            beta_hist(k + 1) = beta_sub;
            delta_cmd_hist(k + 1) = u_app(1);
            delta_app_hist(k + 1) = u_app(1);
            Fx_cmd_hist(k + 1) = u_app(2);
            Fx_app_hist(k + 1) = u_app(2);
            Fx_eff_hist(k + 1) = diag_sub.Fx_r_eff;
            alpha_f_hist(k + 1) = diag_sub.alpha_f;
            alpha_r_hist(k + 1) = diag_sub.alpha_r;
            Fy_f_hist(k + 1) = diag_sub.Fy_f;
            Fy_r_hist(k + 1) = diag_sub.Fy_r;
            Fy_r_cap_hist(k + 1) = diag_sub.Fy_r_cap;
            [mu_s_sub, mu_f_sub, mu_r_sub] = split_mu_log(mu_sub);
            mu_hist(k + 1) = mu_s_sub;
            mu_f_hist(k + 1) = mu_f_sub;
            mu_r_hist(k + 1) = mu_r_sub;
            out_f_hist(k + 1) = diag_sub.alpha_f_out_of_domain;
            out_r_hist(k + 1) = diag_sub.alpha_r_out_of_domain;
            solver_status_hist(k + 1) = last_status;
            step_compute_ms_hist(k + 1) = 0.0;
            break_outer_substep = true;
            break;
        end
        if ~all(isfinite(x))
            break;
        end
    end
    if break_outer_substep
        break;
    end
end

% Trim arrays to executed samples
idx = 1:last_sample_idx;
X_hist = X_hist(idx, :);

% Global-to-polar consistency cross-check
[e_r_global, e_chi_global] = polar_error_kinematics('global_to_polar', ...
    X_hist(:, 4:6), X_hist(:, 1:3), R_star, center);

% Pack structured simulation result
sim = struct();
sim.t = t_hist(idx);
sim.dt_sim = dt_sim;
sim.Ts_ctrl = Ts_ctrl;
sim.substeps = substeps;
sim.R_star = R_star;
sim.center = center;
sim.x = X_hist;

sim.vx = X_hist(:, 1);
sim.vy = X_hist(:, 2);
sim.r  = X_hist(:, 3);
sim.X  = X_hist(:, 4);
sim.Y  = X_hist(:, 5);
sim.psi = X_hist(:, 6);
sim.e_r = X_hist(:, 7);
sim.e_chi = X_hist(:, 8);
sim.e_chi_deg = rad2deg(sim.e_chi);
sim.V = V_hist(idx);
sim.beta = beta_hist(idx);
sim.beta_deg = rad2deg(sim.beta);

sim.delta_cmd_rad = delta_cmd_hist(idx);
sim.delta_applied_rad = delta_app_hist(idx);
sim.Fx_r_cmd_N = Fx_cmd_hist(idx);
sim.Fx_r_applied_N = Fx_app_hist(idx);
sim.Fx_r_eff_N = Fx_eff_hist(idx);

sim.alpha_f = alpha_f_hist(idx);
sim.alpha_r = alpha_r_hist(idx);
sim.Fy_f = Fy_f_hist(idx);
sim.Fy_r = Fy_r_hist(idx);
sim.Fy_r_cap = Fy_r_cap_hist(idx);
sim.mu_scale = mu_hist(idx);
sim.mu_scale_f = mu_f_hist(idx);
sim.mu_scale_r = mu_r_hist(idx);
sim.alpha_f_out_of_domain = out_f_hist(idx);
sim.alpha_r_out_of_domain = out_r_hist(idx);

sim.sat_delta_amp = sat_delta_amp(idx);
sim.sat_delta_rate = sat_delta_rate(idx);
sim.sat_Fx_amp = sat_Fx_amp(idx);
sim.sat_Fx_rate = sat_Fx_rate(idx);

sim.solver_status = solver_status_hist(idx);
sim.solver_iterations = solver_iters_hist(idx);
sim.fallback_used = fallback_used_hist(idx);
sim.qp_strict_converged = qp_strict_conv_hist(idx);
sim.qp_feasible_maxiter = qp_maxiter_feas_hist(idx);
sim.sqp_retry_used = sqp_retry_hist(idx);
sim.sqp_kept_prior_iter = sqp_kept_prior_hist(idx);
sim.step_compute_ms = step_compute_ms_hist(idx);
sim.solver_backend = solver_backend;
sim.qp_solver_backend = qp_solver_backend;
sim.u_init = u_init;

sim.n_ctrl_exec = n_ctrl_exec;
sim.ctrl_state_final = ctrl_state;
sim.terminated_early = terminated_early;
sim.substep_terminated = substep_terminated;
sim.substep_violation_detected = substep_violation_detected;
sim.substep_violation_reason = substep_violation_reason;
sim.substep_violation_time_s = substep_violation_time_s;
sim.termination_reason = termination_reason;
sim.termination_time_s = termination_time_s;
sim.er_limit_exceeded = er_limit_exceeded;
sim.er_limit_first_time_s = er_limit_first_time_s;
sim.disturbance_time_s = disturbance_time_s;
sim.impulse_log = impulse_log;

sim.e_r_from_global = e_r_global;
sim.e_chi_from_global = e_chi_global;
finite_mask = all(isfinite(X_hist), 2);
if any(finite_mask)
    sim.polar_er_max_diff = max(abs(sim.e_r(finite_mask) - e_r_global(finite_mask)));
    sim.polar_echi_max_diff = max(abs(polar_error_kinematics('wrap_angle', ...
        sim.e_chi(finite_mask) - e_chi_global(finite_mask))));
else
    sim.polar_er_max_diff = NaN;
    sim.polar_echi_max_diff = NaN;
end

if record_high_rate
    hi_end = min(n_ctrl_exec * substeps + 1, N_sim + 1);
    sim.t_500hz = t_500(1:hi_end);
    sim.x_500hz = X_500(1:hi_end, :);
end
end

% =========================================================================
% Local Helpers
% =========================================================================
function dx = coupled_rhs_8d(x, u, params, mu_scale, R_star)
dx3 = vehicle_dynamics(x(1:3), u, params, mu_scale);
dpose = vehicle_kinematics(x(4:6), x(1:3));
derr = polar_error_kinematics(x(7:8), x(1:3), dx3, R_star);
dx = [dx3; dpose; derr];
end

function x_post = inject_state_impulse(x_pre, imp, R_star, center)
x_post = x_pre;
V_pre = hypot(x_pre(1), x_pre(2));
beta_pre = atan2(x_pre(2), x_pre(1));
beta_new = beta_pre + imp.d_beta_rad;

x_post(1) = V_pre * cos(beta_new);
x_post(2) = V_pre * sin(beta_new);
x_post(3) = x_pre(3) + imp.d_r_rad_s;

% Recompute polar errors from unchanged global pose (X, Y, psi) and rotated
% velocity (vx, vy) so global and polar coordinates stay exact.
[er_imp, echi_imp] = polar_error_kinematics('global_to_polar', ...
    x_post(4:6), x_post(1:3), R_star, center);
x_post(7) = er_imp;
x_post(8) = echi_imp;
end

function [stop_now, reason] = check_step_termination( ...
    x, beta_k, enforce_termination, enforce_er_termination, ...
    beta_max_rad, e_r_max_m, vx_min_m_s)
stop_now = false;
reason = 'none';
if ~all(isfinite(x))
    stop_now = true;
    reason = 'nonfinite';
    return;
end
if ~enforce_termination
    return;
end
if abs(beta_k) > beta_max_rad
    stop_now = true;
    reason = 'beta_exceeded';
elseif x(1) < vx_min_m_s
    stop_now = true;
    reason = 'vx_too_low';
elseif enforce_er_termination && abs(x(7)) > e_r_max_m
    stop_now = true;
    reason = 'e_r_exceeded';
end
end

function [dx, diag] = safe_vehicle_diag(x3, u, params, mu_k)
if all(isfinite(x3)) && all(isfinite(u))
    [dx, diag] = vehicle_dynamics(x3, u, params, mu_k);
else
    dx = nan(3, 1);
    diag = struct( ...
        'alpha_f', NaN, 'alpha_r', NaN, 'Fy_f', NaN, 'Fy_r', NaN, ...
        'Fy_r_cap', NaN, 'Fx_r_eff', NaN, 'V', NaN, 'beta', NaN, ...
        'alpha_f_out_of_domain', false, 'alpha_r_out_of_domain', false);
end
end

function impulses = normalize_impulses(opts)
impulses = struct('t_s', {}, 'd_beta_rad', {}, 'd_r_rad_s', {});
if ~isfield(opts, 'impulse') || isempty(opts.impulse)
    return;
end
raw = opts.impulse;
for i = 1:numel(raw)
    im = raw(i);
    t_s = double(im.t_s);
    if isfield(im, 'd_beta_rad') && ~isempty(im.d_beta_rad)
        db = double(im.d_beta_rad);
    elseif isfield(im, 'd_beta_deg') && ~isempty(im.d_beta_deg)
        db = deg2rad(double(im.d_beta_deg));
    else
        db = 0.0;
    end
    if isfield(im, 'd_r_rad_s') && ~isempty(im.d_r_rad_s)
        dr = double(im.d_r_rad_s);
    else
        dr = 0.0;
    end
    impulses(i) = struct('t_s', t_s, 'd_beta_rad', db, 'd_r_rad_s', dr); %#ok<AGROW>
end
end

function mu = mu_patch_eval(t_q, t_start, t_end, mu_drop, mu_nom)
if t_q >= t_start - 1e-12 && t_q < t_end - 1e-12
    mu = mu_drop;
else
    mu = mu_nom;
end
end

function mu = mu_axle_patch_eval(t_q, f_win, r_win, mu_df, mu_dr, mu_nom)
mf = mu_nom;
mr = mu_nom;
if numel(f_win) == 2 && t_q >= f_win(1) - 1e-12 && t_q < f_win(2) - 1e-12
    mf = mu_df;
end
if numel(r_win) == 2 && t_q >= r_win(1) - 1e-12 && t_q < r_win(2) - 1e-12
    mr = mu_dr;
end
mu = [mf, mr];
end

function [mu_s, mu_f, mu_r] = split_mu_log(mu_k)
if isstruct(mu_k)
    mu_f = double(mu_k.front);
    mu_r = double(mu_k.rear);
    mu_s = min(mu_f, mu_r);
elseif numel(mu_k) == 2
    mu_f = double(mu_k(1));
    mu_r = double(mu_k(2));
    mu_s = min(mu_f, mu_r);
else
    mu_s = double(mu_k(1));
    mu_f = mu_s;
    mu_r = mu_s;
end
end

function mu = eval_mu(mu_spec, t_q, ctrl_idx, sub_idx, N_ctrl, N_sim)
if isa(mu_spec, 'function_handle')
    mu = double(mu_spec(t_q));
elseif isstruct(mu_spec)
    mu = mu_spec;
elseif isscalar(mu_spec) || numel(mu_spec) == 2
    mu = double(mu_spec);
else
    n_m = numel(mu_spec);
    if n_m >= N_sim
        mu = double(mu_spec(min(sub_idx, n_m)));
    elseif n_m >= N_ctrl
        mu = double(mu_spec(min(ctrl_idx, n_m)));
    else
        mu = double(mu_spec(min(ctrl_idx, n_m)));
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
