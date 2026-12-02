function metrics = evaluate_run(sim, ref, params, protocol, opts)
%EVALUATE_RUN Compute all 9 unified evaluation metric groups for a run.
%
%   metrics = evaluate_run(sim, ref)
%   metrics = evaluate_run(sim, ref, params, protocol, opts)
%
% Strictly follows config/eval_schema.json (v1.0) and config/test_protocol.json
% (v1.0) using Base MATLAB only (no Statistics or Control System Toolbox).
%
% Inputs:
%   sim      - Output struct from run_closed_loop_sim() (or compatible struct)
%   ref      - Target equilibrium struct containing:
%                .beta_star (rad) or (.vx_star, .vy_star) or .x5_star
%                .r_star (rad/s)  or .x5_star(3)
%                .V_star (m/s)    or hypot(vx_star, vy_star)
%                .R_star (m)      (optional, defaults to protocol.skidpad.R_star)
%   params   - Optional struct from load_vehicle_params()
%   protocol - Optional struct decoded from config/test_protocol.json
%   opts     - Optional struct with metadata & evaluation overrides:
%                .controller_id    - string (default: 'unknown')
%                .experiment_id    - string (default: 'unknown')
%                .case_id          - string (default: 'default')
%                .solver_backend   - string (default: from sim or 'base_matlab')
%                .seed             - integer or [] (JSON null)
%                .ss_window        - [t_start, t_end] (default: [5.0, 20.0])
%                .t_ref_s          - reference time for T_rec (default: sim.disturbance_time_s or 0.0)
%                .roa_summary      - optional pre-populated RoA summary struct
%                .rl_training_cost - optional pre-populated RL cost struct
%
% Output:
%   metrics  - Struct with all 11 required metadata fields and all 9 metric
%              groups matching config/eval_schema.json. Nullable fields use
%              NaN (numeric) or missing (string) so jsonencode emits null.

root = fileparts(fileparts(mfilename('fullpath')));
if nargin < 3 || isempty(params)
    params = load_vehicle_params(fullfile(root, 'config', 'vehicle_params.json'));
end
if nargin < 4 || isempty(protocol)
    protocol = jsondecode(fileread(fullfile(root, 'config', 'test_protocol.json')));
end
if nargin < 2 || isempty(ref)
    eq_path = fullfile(root, 'config', 'equilibrium_spec.json');
    assert(exist(eq_path, 'file') == 2, 'evaluate_run:MissingReference', ...
        'ref argument is empty and config/equilibrium_spec.json does not exist.');
    ref = jsondecode(fileread(eq_path));
end
if nargin < 5 || isempty(opts)
    opts = struct();
end

% Extract equilibrium reference targets (and optional u_star fallback for step-1 rate)
[beta_star, r_star, V_star, u_star_ref] = extract_reference(ref, protocol);

% Extract protocol thresholds
Ts_ctrl = double(protocol.simulation.Ts_ctrl);
ss_window = double(get_opt(opts, 'ss_window', protocol.simulation.ss_window(:)'));
band = protocol.recovery_band;
term = protocol.termination;

hold_s = double(band.hold_s);
tol_beta_deg = double(band.e_beta_deg);
tol_er_m = double(band.e_r_m);
tol_echi_deg = double(band.e_chi_deg);
tol_r_rad_s = double(band.e_yaw_rate_rad_s);

beta_max_rad = double(term.beta_max_rad);
e_r_max_m = double(term.e_r_max_m);
vx_min_m_s = double(term.vx_min_m_s);

% Extract time series arrays
t = double(sim.t(:));
n_samples = numel(t);
vx = double(sim.vx(:));
r  = double(sim.r(:));
V  = double(sim.V(:));
beta = double(sim.beta(:));
e_r = double(sim.e_r(:));
e_chi = polar_error_kinematics('wrap_angle', double(sim.e_chi(:)));

% Tracking error signals
e_beta_rad = polar_error_kinematics('wrap_angle', beta - beta_star);
e_beta_deg = rad2deg(e_beta_rad);
e_chi_deg  = rad2deg(e_chi);
e_yaw_rate = r - r_star;
e_V        = V - V_star;

% Executed control steps (exclude final terminal sample at t = T_sim)
if isfield(sim, 'n_ctrl_exec') && ~isempty(sim.n_ctrl_exec)
    n_ctrl = double(sim.n_ctrl_exec);
else
    n_ctrl = max(n_samples - 1, 0);
end
n_ctrl = min(n_ctrl, n_samples);

% -------------------------------------------------------------------------
% 1 & 2. Path Tracking + Attitude & Speed Tracking
% -------------------------------------------------------------------------
ss_mask = (t >= ss_window(1) - 1e-9) & (t <= ss_window(2) + 1e-9);
has_ss = any(ss_mask);
ss_sample_count = double(sum(ss_mask));
if has_ss
    ss_window_actual_s = [t(find(ss_mask, 1, 'first')), t(find(ss_mask, 1, 'last'))];
else
    ss_window_actual_s = [NaN, NaN];
end

% -------------------------------------------------------------------------
% 3. Recovery and Survival (Protocol v1.4: 500 Hz substep + Option A terminal settling)
% -------------------------------------------------------------------------
sim_term_early = isfield(sim, 'terminated_early') && logical(sim.terminated_early);
sim_substep_term = isfield(sim, 'substep_terminated') && logical(sim.substep_terminated);
sim_substep_viol = isfield(sim, 'substep_violation_detected') && logical(sim.substep_violation_detected);
sim_term_reason = 'none';
if isfield(sim, 'termination_reason') && ~isempty(sim.termination_reason)
    sim_term_reason = char(sim.termination_reason);
end
sim_term_time = NaN;
if isfield(sim, 'termination_time_s') && ~isempty(sim.termination_time_s) && isfinite(sim.termination_time_s)
    sim_term_time = double(sim.termination_time_s);
end

% Independent trajectory-level verification of protocol termination limits
% (ensures diagnostic runs with enforce_er_termination=false still report
% honest protocol survival/termination metrics)
[traj_violated, traj_reason, traj_time] = check_trajectory_limits( ...
    t, vx, beta, e_r, e_chi, beta_max_rad, e_r_max_m, vx_min_m_s);

if sim_term_early
    survived = false;
    terminated_early = true;
    termination_reason = sim_term_reason;
    termination_time_s = sim_term_time;
    if ~isfinite(termination_time_s)
        termination_time_s = t(end);
    end
elseif sim_substep_viol
    survived = false;
    terminated_early = false; % diagnostic run completed horizon despite 500 Hz substep violation
    termination_reason = char(get_opt(sim, 'substep_violation_reason', 'substep_violation'));
    termination_time_s = double(get_opt(sim, 'substep_violation_time_s', NaN));
elseif traj_violated
    survived = false;
    terminated_early = false; % trajectory ran full horizon (diagnostic mode)
    termination_reason = traj_reason;
    termination_time_s = traj_time;
else
    survived = true;
    terminated_early = false;
    termination_reason = 'none';
    termination_time_s = NaN;
end

% Steady-state window completeness flag (#8): true ONLY if survived & full [5, 20] s covered
ss_window_complete = survived && has_ss && (t(end) >= ss_window(2) - 1e-9);

path_tracking = struct();
if has_ss
    path_tracking.e_r_rmse_m = sqrt(mean(e_r(ss_mask).^2));
    path_tracking.e_r_ss_max_abs_m = max(abs(e_r(ss_mask)));
    path_tracking.e_chi_rmse_deg = sqrt(mean(e_chi_deg(ss_mask).^2));
else
    path_tracking.e_r_rmse_m = NaN;
    path_tracking.e_r_ss_max_abs_m = NaN;
    path_tracking.e_chi_rmse_deg = NaN;
end
path_tracking.e_r_max_abs_m = max(abs(e_r));
path_tracking.e_chi_max_abs_deg = max(abs(e_chi_deg));
path_tracking.ss_window_complete = logical(ss_window_complete);
path_tracking.ss_window_actual_s = ss_window_actual_s;
path_tracking.ss_sample_count = ss_sample_count;

attitude_and_speed_tracking = struct();
if has_ss
    attitude_and_speed_tracking.beta_rmse_deg = sqrt(mean(e_beta_deg(ss_mask).^2));
    attitude_and_speed_tracking.r_rmse_rad_s = sqrt(mean(e_yaw_rate(ss_mask).^2));
    attitude_and_speed_tracking.V_rmse_m_s = sqrt(mean(e_V(ss_mask).^2));
else
    attitude_and_speed_tracking.beta_rmse_deg = NaN;
    attitude_and_speed_tracking.r_rmse_rad_s = NaN;
    attitude_and_speed_tracking.V_rmse_m_s = NaN;
end
attitude_and_speed_tracking.beta_max_abs_err_deg = max(abs(e_beta_deg));
attitude_and_speed_tracking.r_max_abs_err_rad_s = max(abs(e_yaw_rate));
attitude_and_speed_tracking.V_max_abs_err_m_s = max(abs(e_V));

% Determine reference time t_ref for recovery settling time T_rec
if isfield(opts, 't_ref_s') && ~isempty(opts.t_ref_s)
    t_ref_s = double(opts.t_ref_s);
elseif isfield(sim, 'disturbance_time_s') && ~isempty(sim.disturbance_time_s) && isfinite(sim.disturbance_time_s)
    t_ref_s = double(sim.disturbance_time_s);
else
    t_ref_s = 0.0;
end

recovered = false;
T_rec_s = NaN;
first_hold_1_5s_s = NaN;
in_band_at_end = false;
last_exit_time_s = NaN;
final_in_band_duration_s = 0.0;

if survived
    idx_post = find(t >= t_ref_s - 1e-9);
    if ~isempty(idx_post)
        t_post = t(idx_post);
        in_band = (abs(e_beta_deg(idx_post)) <= tol_beta_deg) & ...
                  (abs(e_r(idx_post)) <= tol_er_m) & ...
                  (abs(e_chi_deg(idx_post)) <= tol_echi_deg) & ...
                  (abs(e_yaw_rate(idx_post)) <= tol_r_rad_s);

        n_post = numel(in_band);
        in_band_at_end = logical(in_band(end));

        % 1) Earliest contiguous >= hold_s window (logged for full transparency)
        k = 1;
        while k <= n_post
            if in_band(k)
                run_start = k;
                while k < n_post && in_band(k + 1)
                    k = k + 1;
                end
                run_end = k;
                dur = t_post(run_end) - t_post(run_start);
                if dur >= hold_s - 1e-9
                    first_hold_1_5s_s = max(0.0, t_post(run_start) - t_ref_s);
                    break;
                end
            end
            k = k + 1;
        end

        % 2) Last exit transition (inside -> outside) after t_ref_s
        if n_post >= 2
            exit_idx = find(in_band(1:end-1) & ~in_band(2:end), 1, 'last');
            if ~isempty(exit_idx)
                last_exit_time_s = t_post(exit_idx + 1);
            end
        end

        % 3) Strict Option A terminal settling (Protocol v1.4):
        %    Must remain continuously inside all 4 tolerances through t = T_sim
        %    for >= hold_s (1.5 s).
        if in_band_at_end
            j_start = n_post;
            while j_start > 1 && in_band(j_start - 1)
                j_start = j_start - 1;
            end
            final_in_band_duration_s = t_post(n_post) - t_post(j_start);
            if final_in_band_duration_s >= hold_s - 1e-9
                recovered = true;
                T_rec_s = max(0.0, t_post(j_start) - t_ref_s);
            end
        end
    end
end

recovery_and_survival = struct( ...
    'survived', logical(survived), ...
    'recovered', logical(recovered), ...
    'T_rec_s', T_rec_s, ...
    'first_hold_1_5s_s', first_hold_1_5s_s, ...
    'in_band_at_end', logical(in_band_at_end), ...
    'last_exit_time_s', last_exit_time_s, ...
    'final_in_band_duration_s', final_in_band_duration_s, ...
    'terminated_early', logical(terminated_early), ...
    'substep_terminated', logical(sim_substep_term), ...
    'termination_reason', termination_reason, ...
    'termination_status', map_termination_status(termination_reason), ...
    'termination_time_s', termination_time_s);

% -------------------------------------------------------------------------
% 4. RoA Summary (populated for exp05a grid aggregates; null for single run)
% -------------------------------------------------------------------------
if isfield(opts, 'roa_summary') && ~isempty(opts.roa_summary)
    roa_summary = opts.roa_summary;
else
    roa_summary = struct( ...
        'applicable', false, ...
        'roa_success_count', NaN, ...
        'roa_total_points', NaN, ...
        'roa_success_rate_pct', NaN, ...
        'roa_area_deg_rad_s', NaN, ...
        'roa_domain_area_deg_rad_s', NaN);
end

% -------------------------------------------------------------------------
% 5. Control Effort and Smoothness (#3: include initial step u_0 -> u_1)
% -------------------------------------------------------------------------
if n_ctrl >= 1
    delta_app_deg = rad2deg(double(sim.delta_applied_rad(1:n_ctrl)));
    Fx_app_N = double(sim.Fx_r_applied_N(1:n_ctrl));
    t_ctrl = t(1:n_ctrl);

    delta_rms_deg = sqrt(mean(delta_app_deg.^2));
    delta_peak_abs_deg = max(abs(delta_app_deg));
    Fx_r_rms_N = sqrt(mean(Fx_app_N.^2));
    Fx_r_peak_N = max(abs(Fx_app_N));

    % Prepend known initial actuator state u_0 (sim.u_init or u_star fallback)
    % so step-1 slew rate (u_0 -> u_1) is never omitted (#3 fix).
    if isfield(sim, 'u_init') && numel(sim.u_init) == 2 && all(isfinite(sim.u_init))
        u0_ref = double(sim.u_init(:));
    elseif ~isempty(u_star_ref) && numel(u_star_ref) == 2 && all(isfinite(u_star_ref))
        u0_ref = double(u_star_ref(:));
    else
        u0_ref = [double(sim.delta_applied_rad(1)); double(sim.Fx_r_applied_N(1))];
    end

    delta_seq_deg = [rad2deg(u0_ref(1)); delta_app_deg(:)];
    Fx_seq_N      = [u0_ref(2); Fx_app_N(:)];
    if n_ctrl >= 2
        dt_step = [Ts_ctrl; diff(t_ctrl(:))];
    else
        dt_step = Ts_ctrl;
    end
    dt_step(dt_step <= 0) = Ts_ctrl;

    delta_rate_deg_s = diff(delta_seq_deg) ./ dt_step;
    Fx_rate_N_s      = diff(Fx_seq_N) ./ dt_step;
    delta_rate_rms_deg_s      = sqrt(mean(delta_rate_deg_s.^2));
    delta_rate_peak_abs_deg_s = max(abs(delta_rate_deg_s));
    Fx_r_rate_rms_N_s         = sqrt(mean(Fx_rate_N_s.^2));
    Fx_r_rate_peak_abs_N_s    = max(abs(Fx_rate_N_s));
else
    delta_rms_deg = NaN;
    delta_peak_abs_deg = NaN;
    delta_rate_rms_deg_s = NaN;
    delta_rate_peak_abs_deg_s = NaN;
    Fx_r_rms_N = NaN;
    Fx_r_peak_N = NaN;
    Fx_r_rate_rms_N_s = NaN;
    Fx_r_rate_peak_abs_N_s = NaN;
end

control_effort_and_smoothness = struct( ...
    'delta_rms_deg', delta_rms_deg, ...
    'delta_peak_abs_deg', delta_peak_abs_deg, ...
    'delta_rate_rms_deg_s', delta_rate_rms_deg_s, ...
    'delta_rate_peak_abs_deg_s', delta_rate_peak_abs_deg_s, ...
    'Fx_r_rms_N', Fx_r_rms_N, ...
    'Fx_r_peak_N', Fx_r_peak_N, ...
    'Fx_r_rate_rms_N_s', Fx_r_rate_rms_N_s, ...
    'Fx_r_rate_peak_abs_N_s', Fx_r_rate_peak_abs_N_s);

% -------------------------------------------------------------------------
% 6. Saturation and Feasibility
% -------------------------------------------------------------------------
if n_ctrl >= 1
    if isfield(sim, 'sat_delta_amp') && numel(sim.sat_delta_amp) >= n_ctrl
        d_amp = logical(sim.sat_delta_amp(1:n_ctrl));
        d_rate = logical(sim.sat_delta_rate(1:n_ctrl));
        f_amp = logical(sim.sat_Fx_amp(1:n_ctrl));
        f_rate = logical(sim.sat_Fx_rate(1:n_ctrl));
    else
        % Reconstruct saturation flags from applied trajectory if absent
        d_amp = false(n_ctrl, 1);
        d_rate = false(n_ctrl, 1);
        f_amp = false(n_ctrl, 1);
        f_rate = false(n_ctrl, 1);
        for k = 1:n_ctrl
            u_k = [sim.delta_applied_rad(k); sim.Fx_r_applied_N(k)];
            if k == 1
                u_p = [];
            else
                u_p = [sim.delta_applied_rad(k - 1); sim.Fx_r_applied_N(k - 1)];
            end
            [~, sf] = apply_actuator_limits(u_k, u_p, params, Ts_ctrl);
            d_amp(k) = sf.delta_amp_sat;
            d_rate(k) = sf.delta_rate_sat;
            f_amp(k) = sf.Fx_amp_sat;
            f_rate(k) = sf.Fx_rate_sat;
        end
    end

    delta_sat_ratio = mean(double(d_amp));
    Fx_r_sat_ratio = mean(double(f_amp));
    delta_rate_sat_ratio = mean(double(d_rate));
    Fx_r_rate_sat_ratio = mean(double(f_rate));

    s_status = double(sim.solver_status(1:n_ctrl));
    solver_usable_steps = int64(sum(s_status >= 0));
    solver_infeasible_steps = int64(sum(s_status < 0));
    if isfield(sim, 'fallback_used') && numel(sim.fallback_used) >= n_ctrl
        solver_fallback_steps = int64(sum(logical(sim.fallback_used(1:n_ctrl))));
    else
        solver_fallback_steps = solver_infeasible_steps;
    end
    if isfield(sim, 'qp_strict_converged') && numel(sim.qp_strict_converged) >= n_ctrl
        solver_strict_converged_steps = int64(sum(logical(sim.qp_strict_converged(1:n_ctrl))));
    else
        solver_strict_converged_steps = int64(sum(s_status == 0));
    end
    if isfield(sim, 'qp_feasible_maxiter') && numel(sim.qp_feasible_maxiter) >= n_ctrl
        solver_feasible_maxiter_steps = int64(sum(logical(sim.qp_feasible_maxiter(1:n_ctrl))));
    else
        solver_feasible_maxiter_steps = int64(sum(s_status == 1));
    end
    if isfield(sim, 'sqp_retry_used') && numel(sim.sqp_retry_used) >= n_ctrl
        solver_sqp_retry_steps = int64(sum(logical(sim.sqp_retry_used(1:n_ctrl))));
    else
        solver_sqp_retry_steps = int64(0);
    end
    if isfield(sim, 'sqp_kept_prior_iter') && numel(sim.sqp_kept_prior_iter) >= n_ctrl
        solver_sqp_kept_prior_steps = int64(sum(logical(sim.sqp_kept_prior_iter(1:n_ctrl))));
    else
        solver_sqp_kept_prior_steps = int64(0);
    end
    solver_success_rate_pct = 100.0 * mean(double(s_status >= 0));
else
    delta_sat_ratio = 0.0;
    Fx_r_sat_ratio = 0.0;
    delta_rate_sat_ratio = 0.0;
    Fx_r_rate_sat_ratio = 0.0;
    solver_usable_steps = int64(0);
    solver_strict_converged_steps = int64(0);
    solver_feasible_maxiter_steps = int64(0);
    solver_sqp_retry_steps = int64(0);
    solver_sqp_kept_prior_steps = int64(0);
    solver_infeasible_steps = int64(0);
    solver_fallback_steps = int64(0);
    solver_success_rate_pct = 0.0;
end

saturation_and_feasibility = struct( ...
    'delta_sat_ratio', delta_sat_ratio, ...
    'Fx_r_sat_ratio', Fx_r_sat_ratio, ...
    'delta_rate_sat_ratio', delta_rate_sat_ratio, ...
    'Fx_r_rate_sat_ratio', Fx_r_rate_sat_ratio, ...
    'solver_usable_steps', double(solver_usable_steps), ...
    'solver_strict_converged_steps', double(solver_strict_converged_steps), ...
    'solver_feasible_maxiter_steps', double(solver_feasible_maxiter_steps), ...
    'solver_sqp_retry_steps', double(solver_sqp_retry_steps), ...
    'solver_sqp_kept_prior_steps', double(solver_sqp_kept_prior_steps), ...
    'solver_infeasible_steps', double(solver_infeasible_steps), ...
    'solver_fallback_steps', double(solver_fallback_steps), ...
    'solver_success_rate_pct', solver_success_rate_pct);

% -------------------------------------------------------------------------
% 7. Tire Domain Telemetry
% -------------------------------------------------------------------------
alpha_lim_rad = params.alpha_official_max_rad;
alpha_lim_deg = params.alpha_official_max_deg;
alpha_f = double(sim.alpha_f(:));
alpha_r = double(sim.alpha_r(:));

tire_domain_telemetry = struct( ...
    'alpha_official_max_rad', alpha_lim_rad, ...
    'alpha_official_max_deg', alpha_lim_deg, ...
    'alpha_f_extrap_ratio', mean(double(abs(alpha_f) > alpha_lim_rad)), ...
    'alpha_r_extrap_ratio', mean(double(abs(alpha_r) > alpha_lim_rad)), ...
    'alpha_f_max_abs_deg', max(abs(rad2deg(alpha_f))), ...
    'alpha_r_max_abs_deg', max(abs(rad2deg(alpha_r))));

% -------------------------------------------------------------------------
% 8. Compute Time Statistics (Base MATLAB only)
% -------------------------------------------------------------------------
if n_ctrl >= 1 && isfield(sim, 'step_compute_ms') && numel(sim.step_compute_ms) >= n_ctrl
    t_ms = double(sim.step_compute_ms(1:n_ctrl));
    t_ms = t_ms(isfinite(t_ms));
else
    t_ms = [];
end

if ~isempty(t_ms)
    step_time_mean_ms = mean(t_ms);
    step_time_median_ms = median(t_ms);
    step_time_p95_ms = base_percentile(t_ms, 95.0);
    step_time_max_ms = max(t_ms);
    overrun_ratio_gt_Ts = mean(double(t_ms > 1000.0 * Ts_ctrl));
else
    step_time_mean_ms = NaN;
    step_time_median_ms = NaN;
    step_time_p95_ms = NaN;
    step_time_max_ms = NaN;
    overrun_ratio_gt_Ts = NaN;
end

compute_time = struct( ...
    'step_time_mean_ms', step_time_mean_ms, ...
    'step_time_median_ms', step_time_median_ms, ...
    'step_time_p95_ms', step_time_p95_ms, ...
    'step_time_max_ms', step_time_max_ms, ...
    'overrun_ratio_gt_Ts', overrun_ratio_gt_Ts);

% -------------------------------------------------------------------------
% 9. RL Training Cost (placeholder null for model-based controllers)
% -------------------------------------------------------------------------
if isfield(opts, 'rl_training_cost') && ~isempty(opts.rl_training_cost)
    rl_training_cost = opts.rl_training_cost;
else
    rl_training_cost = struct( ...
        'applicable', false, ...
        'num_envs', NaN, ...
        'total_env_steps', NaN, ...
        'wall_time_s', NaN, ...
        'gpu_device', missing, ...
        'num_seeds', NaN, ...
        'ablation_tag', missing);
end

% -------------------------------------------------------------------------
% Assemble Top-Level Schema Struct (11 Metadata Fields + 9 Metric Groups)
% -------------------------------------------------------------------------
default_backend = 'base_matlab';
if isfield(sim, 'solver_backend') && ~isempty(sim.solver_backend)
    default_backend = char(sim.solver_backend);
end

seed_val = NaN;
if isfield(opts, 'seed') && ~isempty(opts.seed) && isfinite(opts.seed)
    seed_val = double(opts.seed);
end

metrics = struct();
% Required metadata fields (config/eval_schema.json v1.1)
metrics.schema_version = '1.1';
metrics.controller_id = char(get_opt(opts, 'controller_id', 'unknown'));
metrics.experiment_id = char(get_opt(opts, 'experiment_id', 'unknown'));
metrics.case_id = char(get_opt(opts, 'case_id', 'default'));
metrics.vehicle_params_version = char(params.version);
metrics.test_protocol_version = char(protocol.version);
metrics.solver_backend = char(get_opt(opts, 'solver_backend', default_backend));
metrics.matlab_version = version;
metrics.hardware_cpu = detect_cpu_name();
metrics.generated_utc = char(datetime('now', 'TimeZone', 'UTC', ...
    'Format', 'yyyy-MM-dd''T''HH:mm:ss''Z'''));
metrics.seed = seed_val;

% Nine metric groups
metrics.path_tracking = path_tracking;
metrics.attitude_and_speed_tracking = attitude_and_speed_tracking;
metrics.recovery_and_survival = recovery_and_survival;
metrics.roa_summary = roa_summary;
metrics.control_effort_and_smoothness = control_effort_and_smoothness;
metrics.saturation_and_feasibility = saturation_and_feasibility;
metrics.tire_domain_telemetry = tire_domain_telemetry;
metrics.compute_time = compute_time;
metrics.rl_training_cost = rl_training_cost;
end

% =========================================================================
% Local Helpers
% =========================================================================
function [beta_star, r_star, V_star, u_star] = extract_reference(ref, protocol)
% Unwrap nested equilibrium_spec.json formats automatically
if isstruct(ref)
    if isfield(ref, 'drift_equilibrium') && isstruct(ref.drift_equilibrium)
        ref = ref.drift_equilibrium;
    elseif isfield(ref, 'nominal') && isstruct(ref.nominal) && isfield(ref.nominal, 'drift')
        ref = ref.nominal.drift;
    elseif isfield(ref, 'drift') && isstruct(ref.drift)
        ref = ref.drift;
    end
end

u_star = [];
if isstruct(ref)
    if isfield(ref, 'u_star') && numel(ref.u_star) == 2
        u_star = double(ref.u_star(:));
    elseif isfield(ref, 'delta_rad') && isfield(ref, 'Fx_r_N')
        u_star = [double(ref.delta_rad); double(ref.Fx_r_N)];
    end
end

if isfield(ref, 'x5_star') && numel(ref.x5_star) >= 3
    vx_s = double(ref.x5_star(1));
    vy_s = double(ref.x5_star(2));
    r_star = double(ref.x5_star(3));
    V_star = hypot(vx_s, vy_s);
    beta_star = atan2(vy_s, vx_s);
elseif isfield(ref, 'x3_star') && numel(ref.x3_star) >= 3
    vx_s = double(ref.x3_star(1));
    vy_s = double(ref.x3_star(2));
    r_star = double(ref.x3_star(3));
    V_star = hypot(vx_s, vy_s);
    beta_star = atan2(vy_s, vx_s);
else
    if isfield(ref, 'beta_star')
        beta_star = double(ref.beta_star);
    elseif isfield(ref, 'beta_star_rad')
        beta_star = double(ref.beta_star_rad);
    elseif isfield(ref, 'beta_star_deg')
        beta_star = deg2rad(double(ref.beta_star_deg));
    elseif isfield(ref, 'vx_star') && isfield(ref, 'vy_star')
        beta_star = atan2(double(ref.vy_star), double(ref.vx_star));
    else
        error('evaluate_run:MissingReference', 'ref must provide beta_star (or vx_star/vy_star or x5_star).');
    end

    if isfield(ref, 'V_star')
        V_star = double(ref.V_star);
    elseif isfield(ref, 'vx_star') && isfield(ref, 'vy_star')
        V_star = hypot(double(ref.vx_star), double(ref.vy_star));
    else
        V_star = double(protocol.skidpad.V_star);
    end

    if isfield(ref, 'r_star')
        r_star = double(ref.r_star);
    elseif isfield(ref, 'r_star_rad_s')
        r_star = double(ref.r_star_rad_s);
    else
        R_star = double(get_opt(ref, 'R_star', protocol.skidpad.R_star));
        r_star = V_star / R_star;
    end
end
end

function [violated, reason, viol_time] = check_trajectory_limits( ...
    t, vx, beta, e_r, e_chi, beta_max_rad, e_r_max_m, vx_min_m_s)
violated = false;
reason = 'none';
viol_time = NaN;

for k = 1:numel(t)
    if ~isfinite(vx(k)) || ~isfinite(beta(k)) || ~isfinite(e_r(k)) || ~isfinite(e_chi(k))
        violated = true;
        reason = 'nonfinite';
        viol_time = t(k);
        return;
    end
    if abs(beta(k)) > beta_max_rad
        violated = true;
        reason = 'beta_exceeded';
        viol_time = t(k);
        return;
    end
    if vx(k) < vx_min_m_s
        violated = true;
        reason = 'vx_too_low';
        viol_time = t(k);
        return;
    end
    if abs(e_r(k)) > e_r_max_m
        violated = true;
        reason = 'e_r_exceeded';
        viol_time = t(k);
        return;
    end
end
end

function status = map_termination_status(reason)
switch char(reason)
    case 'none'
        status = 'completed';
    case 'beta_exceeded'
        status = 'spinout_beta';
    case 'e_r_exceeded'
        status = 'off_track_er';
    case 'vx_too_low'
        status = 'stall_vx';
    case {'nonfinite', 'solver_failure'}
        status = 'solver_failure';
    otherwise
        status = char(reason);
end
end

function q = base_percentile(x, p)
% Pure Base MATLAB linear interpolation percentile (Type-7 / NumPy standard).
s = sort(x(:));
n = numel(s);
if n == 1
    q = s(1);
    return;
end
pos = 1.0 + (n - 1.0) * (p / 100.0);
lo = floor(pos);
hi = ceil(pos);
if lo == hi
    q = s(lo);
else
    frac = pos - lo;
    q = s(lo) + frac * (s(hi) - s(lo));
end
end

function cpu_name = detect_cpu_name()
persistent cached_cpu
if ~isempty(cached_cpu)
    cpu_name = cached_cpu;
    return;
end
cpu_name = 'unknown';
try
    if isunix && exist('/proc/cpuinfo', 'file') == 2
        txt = fileread('/proc/cpuinfo');
        tok = regexp(txt, 'model name\s*:\s*([^\n\r]+)', 'tokens', 'once');
        if ~isempty(tok)
            cpu_name = strtrim(tok{1});
        end
    end
catch
    cpu_name = 'unknown';
end
cached_cpu = cpu_name;
end

function val = get_opt(opts, field, default_val)
if isfield(opts, field) && ~isempty(opts.(field))
    val = opts.(field);
else
    val = default_val;
end
end
