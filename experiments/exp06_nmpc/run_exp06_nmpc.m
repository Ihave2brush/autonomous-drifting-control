function summary = run_exp06_nmpc(opts)
%RUN_EXP06_NMPC Execute full Tier 2 NMPC benchmark suite (Exp 4A, 4B, 5A, 5B,
% 6A, 6B, 6C) for the 5D RTI / Adaptive Gauss-Newton SQP NMPC controller.
%
%   summary = run_exp06_nmpc()
%   summary = run_exp06_nmpc(opts)
%
% Reads dynamically from:
%   - config/vehicle_params.json   (v1.0)
%   - config/test_protocol.json    (v1.3)
%   - config/equilibrium_spec.json (v1.0)
%   - config/tier1_weights.json    (v1.0)
%
% Writes standardized CSV/JSON outputs to results/exp06_nmpc/:
%   - NMPC_<case_id>_timeseries.csv & _metrics.json (Exp 4A, 4B, 5B, 6A, 6B, 6C)
%   - exp05a_roa_grid.csv & exp05a_roa_summary.json (13x13 = 169-pt 2D RoA)
%   - nmpc_tier2_summary.json (consolidated metrics, tuning config, SQP/QP & timing stats)

if nargin < 1 || isempty(opts)
    opts = struct();
end

root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(root, 'config'), fullfile(root, 'models'), ...
    fullfile(root, 'controllers'), fullfile(root, 'controllers', 'generated'), ...
    fullfile(root, 'eval'));

out_dir = fullfile(root, 'results', 'exp06_nmpc');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

% Ensure generated pure-numeric dynamics exist
if exist('nmpc_disc_step', 'file') ~= 2 || exist('nmpc_disc_step_jac', 'file') ~= 2
    generate_nmpc_dynamics();
end

params  = load_vehicle_params(fullfile(root, 'config', 'vehicle_params.json'));
proto   = jsondecode(fileread(fullfile(root, 'config', 'test_protocol.json')));
eq_spec = jsondecode(fileread(fullfile(root, 'config', 'equilibrium_spec.json')));
weights = jsondecode(fileread(fullfile(root, 'config', 'tier1_weights.json')));

eq_d = eq_spec.nominal.drift;
x5_star = double(eq_d.x5_star(:));
u_star  = double(eq_d.u_star(:));
V_star  = double(eq_d.V_m_s);
R_star  = double(eq_d.R_m);
beta_star = double(eq_d.beta_rad);
r_star  = double(eq_d.r_star);

T_sim = double(proto.simulation.T_sim);

% Construct Tier 2 NMPC controller (aligned Tier 1 Q_5, R, P_5, N_p = 25)
[ctrl_fn, ctrl_state0, cfg] = nmpc_controller(opts);

% JIT warmup outside timed experiments (both unconstrained & constrained paths)
for w = 1:10
    [~, ~, ~] = ctrl_fn(x5_star + [0.1; -0.1; 0.05; 0.2; 0.02], u_star, 0.0, ctrl_state0);
    [~, ~, ~] = ctrl_fn(x5_star + [-2.0; -2.5; 0.7; 2.0; -0.2], u_star, 0.0, ctrl_state0);
end

fprintf('\n========================================================================\n');
fprintf('  Experiment 6 / Tier 2: 5D RTI/SQP NMPC (N_p=%d, Base MATLAB SQP+QP)\n', cfg.N_p);
fprintf('  Aligned Tier 1 weights: Q_5=diag([1,2,25,1,40]), R=diag([5,5e-8]), P_scale=%.2f\n', cfg.P_scale);
fprintf('  Nominal drift eq: R*=%.1f m, V*=%.2f m/s, beta*=%.3f deg, delta*=%.3f deg, Fx*=%.1f N\n', ...
    R_star, V_star, rad2deg(beta_star), rad2deg(u_star(1)), u_star(2));
fprintf('========================================================================\n');

named_step_ms = [];
named_ctrl_steps = 0;
named_case_count = 0;
named_early_terms = 0;
all_step_ms  = [];
all_sqp_iters = [];
all_qp_iters = [];
total_usable = 0;
total_strict_conv = 0;
total_maxiter_feas = 0;
total_sqp_retry = 0;
total_sqp_kept_prior = 0;
total_infeasible = 0;
total_fallback = 0;
total_ctrl_steps = 0;
full_early_terms = 0;

% Helper to run one closed-loop episode, evaluate, save, and accumulate telemetry
    function [m_out, sim_out] = run_and_log(exp_id, case_id, x0_5d, sim_opts, save_flag, t_ref_override)
        sim_opts.T_sim = T_sim;
        sim_opts.R_star = R_star;
        sim_opts.u_init = u_star;
        sim_opts.warmup_calls = 2;

        sim_out = run_closed_loop_sim(x0_5d, ctrl_fn, ctrl_state0, params, sim_opts);

        e_opts = struct( ...
            'controller_id', 'NMPC', ...
            'experiment_id', exp_id, ...
            'case_id', case_id, ...
            'solver_backend', cfg.solver_backend);
        if nargin >= 6 && ~isempty(t_ref_override)
            e_opts.t_ref_s = t_ref_override;
        end
        m_out = evaluate_run(sim_out, eq_d, params, proto, e_opts);

        if save_flag
            save_run_outputs(sim_out, m_out, out_dir, sprintf('NMPC_%s', case_id));
        end

        nc = sim_out.n_ctrl_exec;
        named_case_count = named_case_count + 1;
        if sim_out.terminated_early
            named_early_terms = named_early_terms + 1;
            full_early_terms = full_early_terms + 1;
        end
        if nc > 0
            named_step_ms = [named_step_ms; sim_out.step_compute_ms(1:nc)]; %#ok<AGROW>
            named_ctrl_steps = named_ctrl_steps + nc;
            all_step_ms  = [all_step_ms;  sim_out.step_compute_ms(1:nc)]; %#ok<AGROW>
            all_qp_iters = [all_qp_iters; sim_out.solver_iterations(1:nc)]; %#ok<AGROW>
            if isstruct(sim_out.ctrl_state_final) && isfield(sim_out.ctrl_state_final, 'sqp_iters_hist')
                sqp_h = sim_out.ctrl_state_final.sqp_iters_hist;
                all_sqp_iters = [all_sqp_iters; sqp_h(1:min(nc, numel(sqp_h)))]; %#ok<AGROW>
            end
            total_usable         = total_usable         + sum(sim_out.solver_status(1:nc) >= 0);
            total_strict_conv    = total_strict_conv    + sum(sim_out.qp_strict_converged(1:nc));
            total_maxiter_feas   = total_maxiter_feas   + sum(sim_out.qp_feasible_maxiter(1:nc));
            total_sqp_retry      = total_sqp_retry      + sum(sim_out.sqp_retry_used(1:nc));
            total_sqp_kept_prior = total_sqp_kept_prior + sum(sim_out.sqp_kept_prior_iter(1:nc));
            total_infeasible     = total_infeasible     + sum(sim_out.solver_status(1:nc) < 0);
            total_fallback       = total_fallback       + sum(sim_out.fallback_used(1:nc));
            total_ctrl_steps     = total_ctrl_steps     + nc;
        end
    end

% -------------------------------------------------------------------------
% 1. Exp 4A: Small-perturbation steady-state drift tracking (4 cases)
% -------------------------------------------------------------------------
fprintf('\n--- Exp 4A: Steady-State Tracking (4 cases) ---\n');
cases_4a = proto.experiments.exp04a_steady_tracking.cases;
res_4a = cell(numel(cases_4a), 1);
for i = 1:numel(cases_4a)
    c = cases_4a(i);
    b0 = beta_star + deg2rad(double(c.d_beta0_deg));
    x0 = [V_star * cos(b0); V_star * sin(b0); r_star + double(c.d_r0_rad_s); ...
          double(c.d_er0_m); deg2rad(double(c.d_echi0_deg))];
    [m, ~] = run_and_log('exp04a', char(c.id), x0, struct('mu_scale', 1.0), true, 0.0);
    res_4a{i} = m;
    fprintf('  %-18s | surv=%d rec=%d T_rec=%.2fs | SS RMSE: beta=%.4f deg, er=%.4f m, r=%.4f | mean=%.2f ms\n', ...
        char(c.id), m.recovery_and_survival.survived, m.recovery_and_survival.recovered, ...
        m.recovery_and_survival.T_rec_s, m.attitude_and_speed_tracking.beta_rmse_deg, ...
        m.path_tracking.e_r_rmse_m, m.attitude_and_speed_tracking.r_rmse_rad_s, ...
        m.compute_time.step_time_mean_ms);
end

% -------------------------------------------------------------------------
% 2. Exp 4B: Large radial offset recovery (e_r0 = +3.0 m, -3.0 m)
% -------------------------------------------------------------------------
fprintf('\n--- Exp 4B: Radial Offset Recovery (e_r0 = +/-3.0 m) ---\n');
cases_4b = proto.experiments.exp04b_radial_recovery.cases;
res_4b = cell(numel(cases_4b), 1);
for i = 1:numel(cases_4b)
    c = cases_4b(i);
    b0 = beta_star + deg2rad(double(c.d_beta0_deg));
    x0 = [V_star * cos(b0); V_star * sin(b0); r_star + double(c.d_r0_rad_s); ...
          double(c.e_r0_m); deg2rad(double(c.d_echi0_deg))];
    [m, ~] = run_and_log('exp04b', char(c.id), x0, struct('mu_scale', 1.0), true, 0.0);
    res_4b{i} = m;
    fprintf('  %-18s | surv=%d rec=%d T_rec=%.2fs | SS RMSE: beta=%.4f deg, er=%.4f m | max|er|=%.2f m | mean=%.2f ms\n', ...
        char(c.id), m.recovery_and_survival.survived, m.recovery_and_survival.recovered, ...
        m.recovery_and_survival.T_rec_s, m.attitude_and_speed_tracking.beta_rmse_deg, ...
        m.path_tracking.e_r_rmse_m, m.path_tracking.e_r_max_abs_m, ...
        m.compute_time.step_time_mean_ms);
end

% -------------------------------------------------------------------------
% 3. Exp 5B: Mid-run impulsive disturbances at t = 5.0 s (B1, B2)
% -------------------------------------------------------------------------
fprintf('\n--- Exp 5B: Mid-Run Impulse Disturbances (t = 5.0 s) ---\n');
exp5b = proto.experiments.exp05b_midrun_impulse;
t_imp = double(exp5b.t_impulse_s);
cases_5b = exp5b.cases;
res_5b = cell(numel(cases_5b), 1);
for i = 1:numel(cases_5b)
    c = cases_5b(i);
    imp = struct('t_s', t_imp, 'd_beta_rad', double(c.d_beta_rad), 'd_r_rad_s', double(c.d_r_rad_s));
    [m, ~] = run_and_log('exp05b', char(c.id), x5_star, struct('mu_scale', 1.0, 'impulse', imp), true, t_imp);
    res_5b{i} = m;
    fprintf('  %-18s | surv=%d rec=%d T_rec=%.2fs | max|eb|=%.2f deg, max|er|=%.2f m | term=%s | mean=%.2f ms\n', ...
        char(c.id), m.recovery_and_survival.survived, m.recovery_and_survival.recovered, ...
        m.recovery_and_survival.T_rec_s, m.attitude_and_speed_tracking.beta_max_abs_err_deg, ...
        m.path_tracking.e_r_max_abs_m, m.recovery_and_survival.termination_reason, ...
        m.compute_time.step_time_mean_ms);
end

% -------------------------------------------------------------------------
% 4. Exp 6A: Constant road friction mismatch (primary + diagnostic)
% -------------------------------------------------------------------------
fprintf('\n--- Exp 6A: Constant Friction Mismatch ---\n');
exp6a = proto.experiments.exp06a_mu_mismatch;
mu_primary = double(exp6a.mu_scale_values(:))';
if isfield(exp6a, 'diagnostic_mu_scales')
    mu_diag = double(exp6a.diagnostic_mu_scales(:))';
else
    mu_diag = [0.95, 1.05];
end
mu_all = unique([mu_primary, mu_diag], 'sorted');
res_6a = cell(numel(mu_all), 1);
for i = 1:numel(mu_all)
    ms = mu_all(i);
    cid = sprintf('6A_mu_%03d', round(ms * 100));
    [m, ~] = run_and_log('exp06a', cid, x5_star, struct('mu_scale', ms), true, 0.0);
    m.mu_scale = ms;
    m.is_primary = any(abs(mu_primary - ms) < 1e-9);
    res_6a{i} = m;
    fprintf('  mu=%.2f (%-7s) | surv=%d rec=%d T_rec=%.2fs | SS RMSE: beta=%.2f deg, er=%.3f m | term=%s | mean=%.2f ms\n', ...
        ms, ternary(m.is_primary, 'primary', 'diag'), ...
        m.recovery_and_survival.survived, m.recovery_and_survival.recovered, ...
        m.recovery_and_survival.T_rec_s, m.attitude_and_speed_tracking.beta_rmse_deg, ...
        m.path_tracking.e_r_rmse_m, m.recovery_and_survival.termination_reason, ...
        m.compute_time.step_time_mean_ms);
end

% -------------------------------------------------------------------------
% 5. Exp 6B: Mid-run low-friction patch ([6.0, 7.5] s, mu_scale = 0.70)
% -------------------------------------------------------------------------
fprintf('\n--- Exp 6B: Mid-Run Low-Mu Patch ([6.0, 7.5] s, mu=0.70) ---\n');
exp6b = proto.experiments.exp06b_mu_step_drop;
mp = struct( ...
    't_start_s', double(exp6b.t_drop_s(1)), ...
    't_end_s', double(exp6b.t_drop_s(2)), ...
    'mu_scale_drop', double(exp6b.mu_scale_drop), ...
    'mu_scale_nominal', double(exp6b.mu_scale_nominal));
[res_6b, ~] = run_and_log('exp06b', '6B_mu_drop_070', x5_star, ...
    struct('mu_patch', mp), true, double(exp6b.t_drop_s(1)));
fprintf('  6B_mu_drop_070     | surv=%d rec=%d T_rec=%.2fs | max|eb|=%.2f deg, max|er|=%.2f m | term=%s | mean=%.2f ms\n', ...
    res_6b.recovery_and_survival.survived, res_6b.recovery_and_survival.recovered, ...
    res_6b.recovery_and_survival.T_rec_s, res_6b.attitude_and_speed_tracking.beta_max_abs_err_deg, ...
    res_6b.path_tracking.e_r_max_abs_m, res_6b.recovery_and_survival.termination_reason, ...
    res_6b.compute_time.step_time_mean_ms);

% -------------------------------------------------------------------------
% 6. Exp 6C: Per-axle localized pothole / expansion-joint drop (ADR-013)
% -------------------------------------------------------------------------
res_6c = {};
if isfield(proto.experiments, 'exp06c_axle_pothole_drop')
    fprintf('\n--- Exp 6C: Per-Axle Localized Pothole / Grip Drop ---\n');
    exp6c = proto.experiments.exp06c_axle_pothole_drop;
    cases6c = exp6c.cases;
    n6c = numel(cases6c);
    res_6c = cell(n6c, 1);
    for i = 1:n6c
        if iscell(cases6c), ck = cases6c{i}; else, ck = cases6c(i); end
        fw = double(ck.front_drop_s(:)).';
        rw = double(ck.rear_drop_s(:)).';
        t_starts = [];
        if numel(fw) == 2, t_starts(end+1) = fw(1); end %#ok<AGROW>
        if numel(rw) == 2, t_starts(end+1) = rw(1); end %#ok<AGROW>
        t_ref_6c = min(t_starts);
        ap = struct( ...
            'front_drop_s', fw, ...
            'rear_drop_s', rw, ...
            'mu_scale_drop_f', double(ck.mu_scale_drop_f), ...
            'mu_scale_drop_r', double(ck.mu_scale_drop_r), ...
            'mu_scale_nominal', double(exp6c.mu_scale_nominal));
        [m6c, ~] = run_and_log('exp06c', char(ck.id), x5_star, ...
            struct('mu_axle_patch', ap), true, t_ref_6c);
        res_6c{i} = m6c;
        fprintf('  %-22s | surv=%d rec=%d T_rec=%.2fs | max|eb|=%.2f deg, max|er|=%.3f m | term=%s | mean=%.2f ms\n', ...
            char(ck.id), m6c.recovery_and_survival.survived, m6c.recovery_and_survival.recovered, ...
            m6c.recovery_and_survival.T_rec_s, m6c.attitude_and_speed_tracking.beta_max_abs_err_deg, ...
            m6c.path_tracking.e_r_max_abs_m, m6c.recovery_and_survival.termination_reason, ...
            m6c.compute_time.step_time_mean_ms);
    end
end

% -------------------------------------------------------------------------
% 7. Exp 5A: 13x13 = 169-point 2D Region of Attraction (RoA) Grid
% -------------------------------------------------------------------------
fprintf('\n--- Exp 5A: 13x13 (169-point) 2D RoA Grid Sweep ---\n');
t_roa_tic = tic;
exp5a = proto.experiments.exp05a_roa_grid;
beta_grid = double(exp5a.d_beta0_deg_grid(:))';
r_grid    = double(exp5a.d_r0_rad_s_grid(:))';
db_step   = double(exp5a.d_beta0_deg_step);
dr_step   = double(exp5a.d_r0_rad_s_step);
n_total   = numel(beta_grid) * numel(r_grid);

roa_rows = repmat(struct( ...
    'd_beta0_deg', 0.0, 'd_r0_rad_s', 0.0, ...
    'recovered', false, 'completed', false, 'T_rec_s', NaN, ...
    'termination_reason', 'none', ...
    'max_abs_e_beta_deg', 0.0, 'max_abs_e_r_m', 0.0, ...
    'sat_ratio_any_pct', 0.0, 'alpha_r_extrap_ratio', 0.0), n_total, 1);

idx_pt = 0;
for ir = 1:numel(r_grid)
    row_rec = 0;
    for ib = 1:numel(beta_grid)
        idx_pt = idx_pt + 1;
        db0_deg = beta_grid(ib);
        dr0 = r_grid(ir);
        b0 = beta_star + deg2rad(db0_deg);
        x0 = [V_star * cos(b0); V_star * sin(b0); r_star + dr0; 0.0; 0.0];

        sim_pt = run_closed_loop_sim(x0, ctrl_fn, ctrl_state0, params, ...
            struct('T_sim', T_sim, 'R_star', R_star, 'u_init', u_star, ...
                   'mu_scale', 1.0, 'warmup_calls', 0));
        m_pt = evaluate_run(sim_pt, eq_d, params, proto, struct( ...
            'controller_id', 'NMPC', 'experiment_id', 'exp05a', ...
            'case_id', sprintf('pt_%03d', idx_pt), 'solver_backend', cfg.solver_backend, ...
            't_ref_s', 0.0));

        nc = sim_pt.n_ctrl_exec;
        if sim_pt.terminated_early
            full_early_terms = full_early_terms + 1;
        end
        if nc > 0
            any_sat = sim_pt.sat_delta_amp(1:nc) | sim_pt.sat_delta_rate(1:nc) | ...
                      sim_pt.sat_Fx_amp(1:nc) | sim_pt.sat_Fx_rate(1:nc);
            sat_any_pct = 100.0 * mean(double(any_sat));
            all_step_ms  = [all_step_ms;  sim_pt.step_compute_ms(1:nc)]; %#ok<AGROW>
            all_qp_iters = [all_qp_iters; sim_pt.solver_iterations(1:nc)]; %#ok<AGROW>
            if isstruct(sim_pt.ctrl_state_final) && isfield(sim_pt.ctrl_state_final, 'sqp_iters_hist')
                sqp_h = sim_pt.ctrl_state_final.sqp_iters_hist;
                all_sqp_iters = [all_sqp_iters; sqp_h(1:min(nc, numel(sqp_h)))]; %#ok<AGROW>
            end
            total_usable         = total_usable         + sum(sim_pt.solver_status(1:nc) >= 0);
            total_strict_conv    = total_strict_conv    + sum(sim_pt.qp_strict_converged(1:nc));
            total_maxiter_feas   = total_maxiter_feas   + sum(sim_pt.qp_feasible_maxiter(1:nc));
            total_sqp_retry      = total_sqp_retry      + sum(sim_pt.sqp_retry_used(1:nc));
            total_sqp_kept_prior = total_sqp_kept_prior + sum(sim_pt.sqp_kept_prior_iter(1:nc));
            total_infeasible     = total_infeasible     + sum(sim_pt.solver_status(1:nc) < 0);
            total_fallback       = total_fallback       + sum(sim_pt.fallback_used(1:nc));
            total_ctrl_steps     = total_ctrl_steps     + nc;
        else
            sat_any_pct = 0.0;
        end

        roa_rows(idx_pt).d_beta0_deg = db0_deg;
        roa_rows(idx_pt).d_r0_rad_s = dr0;
        roa_rows(idx_pt).recovered = logical(m_pt.recovery_and_survival.recovered);
        roa_rows(idx_pt).completed = logical(m_pt.recovery_and_survival.survived);
        roa_rows(idx_pt).T_rec_s = m_pt.recovery_and_survival.T_rec_s;
        roa_rows(idx_pt).termination_reason = char(m_pt.recovery_and_survival.termination_reason);
        roa_rows(idx_pt).max_abs_e_beta_deg = m_pt.attitude_and_speed_tracking.beta_max_abs_err_deg;
        roa_rows(idx_pt).max_abs_e_r_m = m_pt.path_tracking.e_r_max_abs_m;
        roa_rows(idx_pt).sat_ratio_any_pct = sat_any_pct;
        roa_rows(idx_pt).alpha_r_extrap_ratio = m_pt.tire_domain_telemetry.alpha_r_extrap_ratio;
        row_rec = row_rec + double(roa_rows(idx_pt).recovered);
    end
    fprintf('  Row %2d/13 (d_r0=%+5.2f rad/s): %2d/13 recovered (elapsed %.1f s)\n', ...
        ir, r_grid(ir), row_rec, toc(t_roa_tic));
end
roa_wall_s = toc(t_roa_tic);

% Write Exp 5A CSV (identical schema to LQR and Linear MPC)
roa_csv_path = fullfile(out_dir, 'exp05a_roa_grid.csv');
write_roa_csv(roa_csv_path, roa_rows);

rec_mask = [roa_rows.recovered];
comp_mask = [roa_rows.completed];
in_dom_rec_mask = rec_mask & ([roa_rows.alpha_r_extrap_ratio] <= 1e-12);
n_rec = sum(rec_mask);
n_in_dom_rec = sum(in_dom_rec_mask);
n_comp = sum(comp_mask);
rec_rate_pct = 100.0 * n_rec / n_total;
[roa_area, roa_domain_area] = compute_roa_area_trapz(beta_grid, r_grid, rec_mask);

reasons = {roa_rows.termination_reason};
fail_breakdown = struct( ...
    'none_recovered', sum(rec_mask), ...
    'none_survived_unsettled', sum(comp_mask & ~rec_mask), ...
    'beta_exceeded', sum(strcmp(reasons, 'beta_exceeded')), ...
    'e_r_exceeded', sum(strcmp(reasons, 'e_r_exceeded')), ...
    'vx_too_low', sum(strcmp(reasons, 'vx_too_low')), ...
    'nonfinite', sum(strcmp(reasons, 'nonfinite')), ...
    'solver_failure', sum(strcmp(reasons, 'solver_failure')));

T_rec_valid = [roa_rows(rec_mask).T_rec_s];
if isempty(T_rec_valid)
    t_rec_mean = NaN; t_rec_med = NaN; t_rec_max = NaN;
else
    t_rec_mean = mean(T_rec_valid);
    t_rec_med  = median(T_rec_valid);
    t_rec_max  = max(T_rec_valid);
end

roa_summary = struct( ...
    'schema_version', '1.1', ...
    'controller_id', 'NMPC', ...
    'experiment_id', 'exp05a', ...
    'applicable', true, ...
    'roa_success_count', double(n_rec), ...
    'roa_in_domain_success_count', double(n_in_dom_rec), ...
    'roa_extrap_success_count', double(n_rec - n_in_dom_rec), ...
    'roa_survived_count', double(n_comp), ...
    'roa_total_points', double(n_total), ...
    'roa_success_rate_pct', rec_rate_pct, ...
    'roa_area_deg_rad_s', roa_area, ...
    'roa_domain_area_deg_rad_s', roa_domain_area, ...
    'T_rec_mean_s', t_rec_mean, ...
    'T_rec_median_s', t_rec_med, ...
    'T_rec_max_s', t_rec_max, ...
    'wall_time_s', roa_wall_s, ...
    'failure_mode_breakdown', fail_breakdown, ...
    'grid_csv', 'exp05a_roa_grid.csv');

write_json(fullfile(out_dir, 'exp05a_roa_summary.json'), roa_summary);

fprintf('  Exp 5A RoA: %d/%d recovered (in-domain=%d, extrap=%d, %.2f%%), survived=%d/%d, area=%.2f/%.1f deg*rad/s (wall=%.1f s)\n', ...
    n_rec, n_total, n_in_dom_rec, n_rec - n_in_dom_rec, rec_rate_pct, n_comp, n_total, roa_area, roa_domain_area, roa_wall_s);
fprintf('  Failure breakdown: beta=%d, e_r=%d, vx=%d, unsettled=%d, solver/nonfinite=%d\n', ...
    fail_breakdown.beta_exceeded, fail_breakdown.e_r_exceeded, ...
    fail_breakdown.vx_too_low, fail_breakdown.none_survived_unsettled, ...
    fail_breakdown.nonfinite + fail_breakdown.solver_failure);

% -------------------------------------------------------------------------
% Aggregate Compute Timing & SQP/QP Solver Telemetry across Tier 2 Runs (#4, #11)
% -------------------------------------------------------------------------
timing_named = struct( ...
    'case_count', double(named_case_count), ...
    'early_terminations', double(named_early_terms), ...
    'total_ctrl_steps', double(named_ctrl_steps), ...
    'step_time_mean_ms', mean(named_step_ms), ...
    'step_time_median_ms', median(named_step_ms), ...
    'step_time_p95_ms', base_percentile(named_step_ms, 95.0), ...
    'step_time_max_ms', max(named_step_ms), ...
    'overrun_ratio_gt_Ts', mean(double(named_step_ms > 1000.0 * cfg.Ts)));

timing_agg = struct( ...
    'case_count', double(named_case_count + n_total), ...
    'early_terminations', double(full_early_terms), ...
    'total_ctrl_steps', double(total_ctrl_steps), ...
    'step_time_mean_ms', mean(all_step_ms), ...
    'step_time_median_ms', median(all_step_ms), ...
    'step_time_p95_ms', base_percentile(all_step_ms, 95.0), ...
    'step_time_max_ms', max(all_step_ms), ...
    'overrun_ratio_gt_Ts', mean(double(all_step_ms > 1000.0 * cfg.Ts)), ...
    'sqp_iters_mean', mean(all_sqp_iters), ...
    'sqp_iters_median', median(all_sqp_iters), ...
    'sqp_iters_p95', base_percentile(all_sqp_iters, 95.0), ...
    'sqp_iters_max', max(all_sqp_iters), ...
    'qp_iters_mean', mean(all_qp_iters), ...
    'qp_iters_median', median(all_qp_iters), ...
    'qp_iters_p95', base_percentile(all_qp_iters, 95.0), ...
    'qp_iters_max', max(all_qp_iters), ...
    'solver_usable_steps', double(total_usable), ...
    'solver_strict_converged_steps', double(total_strict_conv), ...
    'solver_feasible_maxiter_steps', double(total_maxiter_feas), ...
    'solver_sqp_retry_steps', double(total_sqp_retry), ...
    'solver_sqp_kept_prior_steps', double(total_sqp_kept_prior), ...
    'solver_infeasible_steps', double(total_infeasible), ...
    'solver_fallback_steps', double(total_fallback), ...
    'solver_strict_converged_rate_pct', 100.0 * double(total_strict_conv) / max(1.0, double(total_ctrl_steps)), ...
    'solver_success_rate_pct', 100.0 * double(total_usable) / max(1.0, double(total_ctrl_steps)));

fprintf('\n--- Aggregate NMPC Timing & SQP/QP Telemetry ---\n');
fprintf('  Named (%d cases, %d steps): mean=%.4f ms, p95=%.4f ms, max=%.4f ms, overrun=%.3f%%\n', ...
    named_case_count, named_ctrl_steps, timing_named.step_time_mean_ms, timing_named.step_time_p95_ms, ...
    timing_named.step_time_max_ms, 100 * timing_named.overrun_ratio_gt_Ts);
fprintf('  Full  (%d cases, %d steps): mean=%.4f ms, p95=%.4f ms, max=%.4f ms, overrun=%.3f%%\n', ...
    named_case_count + n_total, total_ctrl_steps, timing_agg.step_time_mean_ms, timing_agg.step_time_p95_ms, ...
    timing_agg.step_time_max_ms, 100 * timing_agg.overrun_ratio_gt_Ts);
fprintf('  SQP/QP status: usable=%d, strict_conv=%d (%.3f%%), maxiter_feas=%d, sqp_retry=%d, kept_prior=%d, infeasible=%d, fallback=%d\n', ...
    total_usable, total_strict_conv, timing_agg.solver_strict_converged_rate_pct, ...
    total_maxiter_feas, total_sqp_retry, total_sqp_kept_prior, total_infeasible, total_fallback);

% Exact tuning configuration & rationale for ADR documentation
tuning_config = struct( ...
    'weights_aligned_with_tier1', true, ...
    'Q_5_diag', diag(cfg.Q5).', ...
    'R_diag', diag(cfg.R).', ...
    'P_5_source', 'frozen tier1_weights.json DARE solution (P_scale = 1.0)', ...
    'P_scale', cfg.P_scale, ...
    'N_p', cfg.N_p, ...
    'horizon_s', cfg.N_p * cfg.Ts, ...
    'discretization', '4-substep exact variational RK4 (offline Symbolic Math Toolbox -> pure-numeric m-files)', ...
    'formulation', 'Condensed multiple-shooting RTI (near eq) + adaptive sequential Gauss-Newton SQP with LM damping and backtracking line search (perturbed)', ...
    'rti_err_thresh', cfg.rti_err_thresh, ...
    'large_err_thresh', cfg.large_err_thresh, ...
    'mid_sqp_iters', cfg.mid_sqp_iters, ...
    'max_sqp_iters', cfg.max_sqp_iters, ...
    'lm_init', cfg.lm_init, ...
    'lm_max', cfg.lm_max, ...
    'sqp_step_tol', cfg.sqp_step_tol, ...
    'sqp_cost_rel_tol', cfg.sqp_cost_rel_tol, ...
    'qp_solver', 'controllers/solve_qp_base.m (Jacobi-equilibrated ADMM max_iter=25 + cost-scaled Mehrotra IPM polish)', ...
    'tuning_rationale', ['Strictly preserved frozen Tier 1 weights (Q_5, R, P_5) and horizon N_p=25 (0.50 s) ' ...
        'for direct apples-to-apple comparison against LQR-5D and Linear MPC. Adaptive SQP schedule uses 1-iter ' ...
        'multiple-shooting RTI when scaled error < 0.50 (fast ~1.3 ms steady-state), 2 SQP iters for moderate ' ...
        'transients, and up to 4 SQP iters with LM regularization and exact nonlinear backtracking line search ' ...
        'for large nonlinear recovery across the Pacejka peak, plus Jacobi-equilibrated Hessian conditioning guard.']);

% Consolidate master Tier 2 NMPC summary JSON
summary = struct();
summary.schema_version = '1.1';
summary.controller_id = 'NMPC';
summary.solver_backend = cfg.solver_backend;
summary.vehicle_params_version = char(params.version);
summary.test_protocol_version = char(proto.version);
summary.equilibrium_spec_version = char(eq_spec.version);
summary.tier1_weights_version = char(weights.version);
summary.N_p = cfg.N_p;
summary.Ts_ctrl_s = cfg.Ts;
summary.tuning_config = tuning_config;
summary.matlab_version = version;
summary.hardware_cpu = res_4a{1}.hardware_cpu;
summary.generated_utc = char(datetime('now', 'TimeZone', 'UTC', ...
    'Format', 'yyyy-MM-dd''T''HH:mm:ss''Z'''));
summary.exp04a = [res_4a{:}];
summary.exp04b = [res_4b{:}];
summary.exp05a = roa_summary;
summary.exp05b = [res_5b{:}];
summary.exp06a = [res_6a{:}];
summary.exp06b = res_6b;
if ~isempty(res_6c)
    summary.exp06c = [res_6c{:}];
end
summary.named_suite_compute_time = timing_named;
summary.aggregate_compute_and_solver = timing_agg;

summary_path = fullfile(out_dir, 'nmpc_tier2_summary.json');
write_json(summary_path, summary);
fprintf('\nSaved NMPC Tier 2 summary: %s\n', summary_path);
end

function write_roa_csv(csv_path, rows)
fid = fopen(csv_path, 'w');
assert(fid > 0, 'run_exp06_nmpc:OpenFailed', 'Cannot open CSV: %s', csv_path);
c = onCleanup(@() fclose(fid));
fprintf(fid, 'd_beta0_deg,d_r0_rad_s,recovered,completed,T_rec_s,termination_reason,max_abs_e_beta_deg,max_abs_e_r_m,sat_ratio_any_pct,alpha_r_extrap_ratio\n');
for i = 1:numel(rows)
    r = rows(i);
    if isfinite(r.T_rec_s)
        t_str = sprintf('%.4f', r.T_rec_s);
    else
        t_str = 'NaN';
    end
    fprintf(fid, '%.4f,%.4f,%d,%d,%s,%s,%.6f,%.6f,%.4f,%.6f\n', ...
        r.d_beta0_deg, r.d_r0_rad_s, int32(r.recovered), int32(r.completed), ...
        t_str, r.termination_reason, r.max_abs_e_beta_deg, r.max_abs_e_r_m, ...
        r.sat_ratio_any_pct, r.alpha_r_extrap_ratio);
end
end

function write_json(json_path, data)
fid = fopen(json_path, 'w');
assert(fid > 0, 'run_exp06_nmpc:OpenFailed', 'Cannot open JSON: %s', json_path);
c = onCleanup(@() fclose(fid));
fwrite(fid, jsonencode(data, 'PrettyPrint', true), 'char');
end

function q = base_percentile(x, p)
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
    q = s(lo) + (pos - lo) * (s(hi) - s(lo));
end
end

function out = ternary(cond, a, b)
if cond
    out = a;
else
    out = b;
end
end
