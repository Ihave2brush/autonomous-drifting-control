function summary = run_exp05_lmpc(opts)
%RUN_EXP05_LMPC Execute full Tier 1 benchmark suite (Exp 4A, 4B, 5A, 5B, 6A, 6B)
% for the 5D Condensed Linear MPC controller using frozen Tier 1 weights.
%
%   summary = run_exp05_lmpc()
%   summary = run_exp05_lmpc(opts)
%
% Reads dynamically from:
%   - config/vehicle_params.json (v1.0)
%   - config/test_protocol.json  (v1.1)
%   - config/equilibrium_spec.json (v1.0)
%   - config/tier1_weights.json  (v1.0)
%
% Writes standardized CSV/JSON outputs to results/exp05_linear_mpc/:
%   - Linear-MPC_<case_id>_timeseries.csv & _metrics.json (Exp 4A, 4B, 5B, 6A, 6B)
%   - exp05a_roa_grid.csv & exp05a_roa_summary.json (13x13 = 169-pt 2D RoA)
%   - lmpc_tier1_summary.json (consolidated metrics, QP telemetry, compute timing)

if nargin < 1 || isempty(opts)
    opts = struct();
end

root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(root, 'config'), fullfile(root, 'models'), ...
    fullfile(root, 'controllers'), fullfile(root, 'eval'));

out_dir = fullfile(root, 'results', 'exp05_linear_mpc');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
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

% Construct Linear MPC controller (single pre-factorization reused across all runs!)
[ctrl_fn, ctrl_state0, cfg] = linear_mpc(opts);

% JIT warmup outside timed experiments
for w = 1:10
    [~, ~, ~] = ctrl_fn(x5_star + [0.1; -0.1; 0.05; 0.2; 0.02], u_star, 0.0, ctrl_state0);
end

fprintf('\n========================================================================\n');
fprintf('  Experiment 5 / Tier 1: 5D Linear MPC (N_p=%d, Base MATLAB ADMM QP)\n', cfg.N_p);
fprintf('  Nominal drift eq: R*=%.1f m, V*=%.2f m/s, beta*=%.3f deg, delta*=%.3f deg, Fx*=%.1f N\n', ...
    R_star, V_star, rad2deg(beta_star), rad2deg(u_star(1)), u_star(2));
fprintf('========================================================================\n');

named_step_ms = [];
named_ctrl_steps = 0;
named_case_count = 0;
named_early_terms = 0;
all_step_ms = [];
all_qp_iters = [];
total_usable = 0;
total_strict_conv = 0;
total_maxiter_feas = 0;
total_infeasible = 0;
total_fallback = 0;
total_ctrl_steps = 0;
full_early_terms = 0;

% Helper to run one closed-loop episode, evaluate, save, and accumulate timing
    function [m_out, sim_out] = run_and_log(exp_id, case_id, x0_5d, sim_opts, save_flag, t_ref_override)
        sim_opts.T_sim = T_sim;
        sim_opts.R_star = R_star;
        sim_opts.u_init = u_star;
        sim_opts.warmup_calls = 2;

        sim_out = run_closed_loop_sim(x0_5d, ctrl_fn, ctrl_state0, params, sim_opts);

        e_opts = struct( ...
            'controller_id', 'Linear-MPC', ...
            'experiment_id', exp_id, ...
            'case_id', case_id, ...
            'solver_backend', cfg.solver_backend);
        if nargin >= 6 && ~isempty(t_ref_override)
            e_opts.t_ref_s = t_ref_override;
        end
        m_out = evaluate_run(sim_out, eq_d, params, proto, e_opts);

        if save_flag
            save_run_outputs(sim_out, m_out, out_dir, sprintf('Linear-MPC_%s', case_id));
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
            total_usable       = total_usable       + sum(sim_out.solver_status(1:nc) >= 0);
            total_strict_conv  = total_strict_conv  + sum(sim_out.qp_strict_converged(1:nc));
            total_maxiter_feas = total_maxiter_feas + sum(sim_out.qp_feasible_maxiter(1:nc));
            total_infeasible   = total_infeasible   + sum(sim_out.solver_status(1:nc) < 0);
            total_fallback     = total_fallback     + sum(sim_out.fallback_used(1:nc));
            total_ctrl_steps   = total_ctrl_steps   + nc;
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
    fprintf('  %-18s | surv=%d rec=%d T_rec=%.2fs | SS RMSE: beta=%.4f deg, er=%.4f m, r=%.4f | mean=%.3f ms\n', ...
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
    fprintf('  %-18s | surv=%d rec=%d T_rec=%.2fs | SS RMSE: beta=%.4f deg, er=%.4f m | max|er|=%.2f m | sat(d/F)=%.1f%%/%.1f%%\n', ...
        char(c.id), m.recovery_and_survival.survived, m.recovery_and_survival.recovered, ...
        m.recovery_and_survival.T_rec_s, m.attitude_and_speed_tracking.beta_rmse_deg, ...
        m.path_tracking.e_r_rmse_m, m.path_tracking.e_r_max_abs_m, ...
        100 * m.saturation_and_feasibility.delta_sat_ratio, ...
        100 * m.saturation_and_feasibility.Fx_r_sat_ratio);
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
    fprintf('  %-18s | surv=%d rec=%d T_rec=%.2fs | max|eb|=%.2f deg, max|er|=%.2f m | term=%s\n', ...
        char(c.id), m.recovery_and_survival.survived, m.recovery_and_survival.recovered, ...
        m.recovery_and_survival.T_rec_s, m.attitude_and_speed_tracking.beta_max_abs_err_deg, ...
        m.path_tracking.e_r_max_abs_m, m.recovery_and_survival.termination_reason);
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
    fprintf('  mu=%.2f (%-7s) | surv=%d rec=%d T_rec=%.2fs | SS RMSE: beta=%.2f deg, er=%.3f m | term=%s\n', ...
        ms, ternary(m.is_primary, 'primary', 'diag'), ...
        m.recovery_and_survival.survived, m.recovery_and_survival.recovered, ...
        m.recovery_and_survival.T_rec_s, m.attitude_and_speed_tracking.beta_rmse_deg, ...
        m.path_tracking.e_r_rmse_m, m.recovery_and_survival.termination_reason);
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
fprintf('  6B_mu_drop_070     | surv=%d rec=%d T_rec=%.2fs | max|eb|=%.2f deg, max|er|=%.2f m | term=%s\n', ...
    res_6b.recovery_and_survival.survived, res_6b.recovery_and_survival.recovered, ...
    res_6b.recovery_and_survival.T_rec_s, res_6b.attitude_and_speed_tracking.beta_max_abs_err_deg, ...
    res_6b.path_tracking.e_r_max_abs_m, res_6b.recovery_and_survival.termination_reason);

% -------------------------------------------------------------------------
% 5c. Exp 6C: Per-axle localized pothole / expansion-joint drop (ADR-013)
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
        fprintf('  %-22s | surv=%d rec=%d T_rec=%.2fs | max|eb|=%.2f deg, max|er|=%.3f m | term=%s\n', ...
            char(ck.id), m6c.recovery_and_survival.survived, m6c.recovery_and_survival.recovered, ...
            m6c.recovery_and_survival.T_rec_s, m6c.attitude_and_speed_tracking.beta_max_abs_err_deg, ...
            m6c.path_tracking.e_r_max_abs_m, m6c.recovery_and_survival.termination_reason);
    end
end

% -------------------------------------------------------------------------
% 6. Exp 5A: 13x13 = 169-point 2D Region of Attraction (RoA) Grid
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
            'controller_id', 'Linear-MPC', 'experiment_id', 'exp05a', ...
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
            total_usable       = total_usable       + sum(sim_pt.solver_status(1:nc) >= 0);
            total_strict_conv  = total_strict_conv  + sum(sim_pt.qp_strict_converged(1:nc));
            total_maxiter_feas = total_maxiter_feas + sum(sim_pt.qp_feasible_maxiter(1:nc));
            total_infeasible   = total_infeasible   + sum(sim_pt.solver_status(1:nc) < 0);
            total_fallback     = total_fallback     + sum(sim_pt.fallback_used(1:nc));
            total_ctrl_steps   = total_ctrl_steps   + nc;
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
    end
end
roa_wall_s = toc(t_roa_tic);

% Write Exp 5A CSV (identical schema to LQR)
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

% Failure mode breakdown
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
    'controller_id', 'Linear-MPC', ...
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
% 6b. Controlled Causal Ablation (#17): Unconstrained Linear MPC (same Np, Q5, R, P5)
% -------------------------------------------------------------------------
fprintf('\n--- Exp 5A Causal Ablation (#17): Unconstrained Linear MPC (169-pt RoA) ---\n');
[fn_unc, st_unc, ~] = linear_mpc(struct('unconstrained', true));
unc_rows = roa_rows;
idx_u = 0;
for ir = 1:numel(r_grid)
    for ib = 1:numel(beta_grid)
        idx_u = idx_u + 1;
        db0_deg = beta_grid(ib);
        dr0 = r_grid(ir);
        b0 = beta_star + deg2rad(db0_deg);
        x0 = [V_star * cos(b0); V_star * sin(b0); r_star + dr0; 0.0; 0.0];
        sim_u = run_closed_loop_sim(x0, fn_unc, st_unc, params, ...
            struct('T_sim', T_sim, 'R_star', R_star, 'u_init', u_star, 'mu_scale', 1.0, 'warmup_calls', 0));
        m_u = evaluate_run(sim_u, eq_d, params, proto, struct( ...
            'controller_id', 'Linear-MPC-Unconstrained', 'experiment_id', 'exp05a_ablation', ...
            'case_id', sprintf('pt_%03d', idx_u), 'solver_backend', 'unconstrained_direct', 't_ref_s', 0.0));
        unc_rows(idx_u).d_beta0_deg = db0_deg;
        unc_rows(idx_u).d_r0_rad_s = dr0;
        unc_rows(idx_u).recovered = logical(m_u.recovery_and_survival.recovered);
        unc_rows(idx_u).completed = logical(m_u.recovery_and_survival.survived);
        unc_rows(idx_u).T_rec_s = m_u.recovery_and_survival.T_rec_s;
        unc_rows(idx_u).termination_reason = char(m_u.recovery_and_survival.termination_reason);
        unc_rows(idx_u).max_abs_e_beta_deg = m_u.attitude_and_speed_tracking.beta_max_abs_err_deg;
        unc_rows(idx_u).max_abs_e_r_m = m_u.path_tracking.e_r_max_abs_m;
        unc_rows(idx_u).sat_ratio_any_pct = 0.0;
        unc_rows(idx_u).alpha_r_extrap_ratio = m_u.tire_domain_telemetry.alpha_r_extrap_ratio;
    end
end
write_roa_csv(fullfile(out_dir, 'exp05a_roa_grid_unconstrained.csv'), unc_rows);
unc_rec_mask = [unc_rows.recovered];
unc_in_dom = sum(unc_rec_mask & ([unc_rows.alpha_r_extrap_ratio] <= 1e-12));
[unc_area, ~] = compute_roa_area_trapz(beta_grid, r_grid, unc_rec_mask);
unconstrained_ablation = struct( ...
    'description', 'Identical N_p=25, Q_5, R, P_5 condensed Linear MPC with horizon constraints disabled (relying only on post-hoc physical actuator saturation, matching LQR-5D).', ...
    'roa_success_count', double(sum(unc_rec_mask)), ...
    'roa_in_domain_success_count', double(unc_in_dom), ...
    'roa_survived_count', double(sum([unc_rows.completed])), ...
    'roa_total_points', double(n_total), ...
    'roa_success_rate_pct', 100.0 * sum(unc_rec_mask) / n_total, ...
    'roa_area_deg_rad_s', unc_area, ...
    'constrained_gain_points', double(n_rec - sum(unc_rec_mask)), ...
    'constrained_gain_area_deg_rad_s', roa_area - unc_area, ...
    'grid_csv', 'exp05a_roa_grid_unconstrained.csv');
fprintf('  Unconstrained Linear MPC RoA: %d/%d (area=%.2f) vs Constrained %d/%d (area=%.2f) -> explicit constraints gain = +%d pts (+%.2f deg*rad/s)\n', ...
    sum(unc_rec_mask), n_total, unc_area, n_rec, n_total, roa_area, ...
    n_rec - sum(unc_rec_mask), roa_area - unc_area);

% -------------------------------------------------------------------------
% Aggregate Compute Timing & QP Solver Telemetry across Tier 1 Runs (#4, #11)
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
    'qp_iters_mean', mean(all_qp_iters), ...
    'qp_iters_median', median(all_qp_iters), ...
    'qp_iters_p95', base_percentile(all_qp_iters, 95.0), ...
    'qp_iters_max', max(all_qp_iters), ...
    'solver_usable_steps', double(total_usable), ...
    'solver_strict_converged_steps', double(total_strict_conv), ...
    'solver_feasible_maxiter_steps', double(total_maxiter_feas), ...
    'solver_infeasible_steps', double(total_infeasible), ...
    'solver_fallback_steps', double(total_fallback), ...
    'solver_strict_converged_rate_pct', 100.0 * double(total_strict_conv) / max(1.0, double(total_ctrl_steps)), ...
    'solver_success_rate_pct', 100.0 * double(total_usable) / max(1.0, double(total_ctrl_steps)));

fprintf('\n--- Aggregate Linear MPC Timing & QP Telemetry ---\n');
fprintf('  Named (%d cases, %d steps): mean=%.4f ms, p95=%.4f ms, max=%.4f ms\n', ...
    named_case_count, named_ctrl_steps, timing_named.step_time_mean_ms, timing_named.step_time_p95_ms, timing_named.step_time_max_ms);
fprintf('  Full  (%d cases, %d steps): mean=%.4f ms, p95=%.4f ms, max=%.4f ms, overrun(>20ms)=%.3f%%\n', ...
    named_case_count + n_total, total_ctrl_steps, timing_agg.step_time_mean_ms, timing_agg.step_time_p95_ms, ...
    timing_agg.step_time_max_ms, 100 * timing_agg.overrun_ratio_gt_Ts);
fprintf('  QP status: usable=%d, strict_conv=%d (%.3f%%), maxiter_feas=%d, infeasible=%d, fallback=%d\n', ...
    total_usable, total_strict_conv, timing_agg.solver_strict_converged_rate_pct, ...
    total_maxiter_feas, total_infeasible, total_fallback);

% Consolidate master Tier 1 Linear MPC summary JSON
summary = struct();
summary.schema_version = '1.1';
summary.controller_id = 'Linear-MPC';
summary.solver_backend = cfg.solver_backend;
summary.vehicle_params_version = char(params.version);
summary.test_protocol_version = char(proto.version);
summary.equilibrium_spec_version = char(eq_spec.version);
summary.tier1_weights_version = char(weights.version);
summary.N_p = cfg.N_p;
summary.Ts_ctrl_s = cfg.Ts;
summary.matlab_version = version;
summary.hardware_cpu = res_4a{1}.hardware_cpu;
summary.generated_utc = char(datetime('now', 'TimeZone', 'UTC', ...
    'Format', 'yyyy-MM-dd''T''HH:mm:ss''Z'''));
summary.exp04a = [res_4a{:}];
summary.exp04b = [res_4b{:}];
summary.exp05a = roa_summary;
summary.exp05a_unconstrained_ablation = unconstrained_ablation;
summary.exp05b = [res_5b{:}];
summary.exp06a = [res_6a{:}];
summary.exp06b = res_6b;
if ~isempty(res_6c)
    summary.exp06c = [res_6c{:}];
end
summary.named_suite_compute_time = timing_named;
summary.aggregate_compute_and_qp = timing_agg;

summary_path = fullfile(out_dir, 'lmpc_tier1_summary.json');
write_json(summary_path, summary);
fprintf('\nSaved Linear MPC Tier 1 summary: %s\n', summary_path);
end

function write_roa_csv(csv_path, rows)
fid = fopen(csv_path, 'w');
assert(fid > 0, 'run_exp05_lmpc:OpenFailed', 'Cannot open CSV: %s', csv_path);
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
assert(fid > 0, 'run_exp05_lmpc:OpenFailed', 'Cannot open JSON: %s', json_path);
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
