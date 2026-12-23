function summary = run_exp07_rl(opts)
%RUN_EXP07_RL Execute full Tier 3 benchmark suite (Exp 4A, 4B, 5A, 5B, 6A, 6B, 6C)
% for all three exported PyTorch RL ablations (RL-Base, RL-DR, RL-DR-Hist)
% using the exact unified MATLAB evaluation harness.
%
%   summary = run_exp07_rl()
%   summary = run_exp07_rl(opts)
%
% Writes standardized CSV/JSON outputs to results/exp07_rl/:
%   - <ablation>_<case_id>_timeseries.csv & _metrics.json (Exp 4A, 4B, 5B, 6A, 6B, 6C)
%   - exp05a_roa_grid_<ablation>.csv & exp05a_roa_summary_<ablation>.json (169-pt RoA)
%   - exp05a_roa_grid.csv & exp05a_roa_summary.json (flagship RL-DR-Hist copy for plotting)
%   - rl_tier3_summary.json (consolidated 3-ablation metrics, 3-seed training costs,
%     PyTorch<->MATLAB parity, Simulink parity, saturation, CPU compute timing)

if nargin < 1 || isempty(opts)
    opts = struct();
end

root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(root, 'config'), fullfile(root, 'models'), ...
    fullfile(root, 'controllers'), fullfile(root, 'eval'));

out_dir = fullfile(root, 'results', 'exp07_rl');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

params  = load_vehicle_params(fullfile(root, 'config', 'vehicle_params.json'));
proto   = jsondecode(fileread(fullfile(root, 'config', 'test_protocol.json')));
eq_spec = jsondecode(fileread(fullfile(root, 'config', 'equilibrium_spec.json')));

eq_d = eq_spec.nominal.drift;
x5_star   = double(eq_d.x5_star(:));
u_star    = double(eq_d.u_star(:));
V_star    = double(eq_d.V_m_s);
R_star    = double(eq_d.R_m);
beta_star = double(eq_d.beta_rad);
r_star    = double(eq_d.r_star);
T_sim     = double(proto.simulation.T_sim);
Ts_ctrl   = double(proto.simulation.Ts_ctrl);

if isfield(opts, 'ablations') && ~isempty(opts.ablations)
    ablations = opts.ablations;
else
    ablations = {'RL-Base', 'RL-Hist', 'RL-DR', 'RL-DR-Hist'};
end

% Load 3-seed training summary if present
train_sum = struct();
train_sum_path = fullfile(out_dir, 'training_summary.json');
if exist(train_sum_path, 'file') == 2
    train_sum = jsondecode(fileread(train_sum_path));
end

% Load Simulink parity summary if present
sl_parity = struct();
sl_parity_path = fullfile(out_dir, 'simulink_rl_parity.json');
if exist(sl_parity_path, 'file') == 2
    sl_parity = jsondecode(fileread(sl_parity_path));
end

ablation_results = struct();

for a_idx = 1:numel(ablations)
    ab = char(ablations{a_idx});
    ab_field = strrep(ab, '-', '_');
    ablation_results.(ab_field) = run_one_ablation( ...
        ab, out_dir, params, proto, eq_d, x5_star, u_star, V_star, R_star, beta_star, r_star, T_sim, Ts_ctrl);
end

summary = struct();
summary.schema_version = '1.0';
summary.controller_ids = ablations;
summary.flagship_controller = 'RL-DR-Hist';
summary.solver_backend = 'pytorch_exported';
summary.vehicle_params_version = char(params.version);
summary.test_protocol_version = char(proto.version);
summary.equilibrium_spec_version = char(eq_spec.version);
summary.Ts_ctrl_s = Ts_ctrl;
summary.matlab_version = version;
first_field = strrep(char(ablations{1}), '-', '_');
summary.hardware_cpu = ablation_results.(first_field).exp04a(1).hardware_cpu;
summary.generated_utc = char(datetime('now', 'TimeZone', 'UTC', ...
    'Format', 'yyyy-MM-dd''T''HH:mm:ss''Z'''));
summary.training_3seed_summary = train_sum;
summary.simulink_parity = sl_parity;
summary.ablations = ablation_results;

summary_path = fullfile(out_dir, 'rl_tier3_summary.json');
write_json(summary_path, summary);
fprintf('\nSaved Tier 3 RL consolidated summary: %s\n', summary_path);
end

function ab_entry = run_one_ablation( ...
    ab, out_dir, params, proto, eq_d, x5_star, u_star, V_star, R_star, beta_star, r_star, T_sim, Ts_ctrl)
    % Fresh-clone reproducibility (#5): prefer tracked _policy.json (self-contained
    % float64 weights + 50 reference vectors); fall back to .mat only if .json absent.
    json_path = fullfile(out_dir, 'policies', sprintf('%s_policy.json', ab));
    mat_path  = fullfile(out_dir, 'policies', sprintf('%s_policy.mat', ab));
    if exist(json_path, 'file') == 2
        policy_path = json_path;
        raw_ref = jsondecode(fileread(json_path)).reference_vectors;
    elseif exist(mat_path, 'file') == 2
        policy_path = mat_path;
        raw_ref = load(mat_path);
    else
        error('run_exp07_rl:MissingPolicy', ...
            'Neither JSON nor MAT policy found for %s under %s', ab, fullfile(out_dir, 'policies'));
    end
    [ctrl_fn, ctrl_state0, cfg] = rl_policy_controller(policy_path);

    % Verify PyTorch <-> MATLAB inference parity right inside the benchmark runner
    parity_res = compute_policy_parity(ctrl_fn, ctrl_state0, raw_ref);

    % JIT warmup outside timed experiments
    cs_w = ctrl_state0;
    for w = 1:20
        [~, cs_w, ~] = ctrl_fn(x5_star + [0.1; -0.1; 0.05; 0.2; 0.02], u_star, 0.0, cs_w);
    end

    fprintf('\n========================================================================\n');
    fprintf('  Experiment 7 / Tier 3: %s (K_hist=%d, obs=%dD, seed=%d, f64 delta=%.2e rad, Fx=%.2e N)\n', ...
        ab, cfg.K_hist, cfg.obs_dim, cfg.seed, parity_res.max_delta_err_f64_rad, parity_res.max_Fx_r_err_f64_N);
    fprintf('========================================================================\n');

    named_step_ms = [];
    named_ctrl_steps = 0;
    named_case_count = 0;
    named_early_terms = 0;
    all_step_ms = [];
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
            'controller_id', ab, ...
            'experiment_id', exp_id, ...
            'case_id', case_id, ...
            'solver_backend', 'pytorch_exported', ...
            'seed', cfg.seed, ...
            'rl_training_cost', cfg.training_cost);
        if nargin >= 6 && ~isempty(t_ref_override)
            e_opts.t_ref_s = t_ref_override;
        end
        m_out = evaluate_run(sim_out, eq_d, params, proto, e_opts);

        if save_flag
            save_run_outputs(sim_out, m_out, out_dir, sprintf('%s_%s', ab, case_id));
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
            all_step_ms = [all_step_ms; sim_out.step_compute_ms(1:nc)]; %#ok<AGROW>
            total_ctrl_steps = total_ctrl_steps + nc;
        end
    end

    % 1. Exp 4A: Steady-State Tracking (4 cases)
    fprintf('\n--- [%s] Exp 4A: Steady-State Tracking (4 cases) ---\n', ab);
    cases_4a = proto.experiments.exp04a_steady_tracking.cases;
    res_4a = cell(numel(cases_4a), 1);
    for i = 1:numel(cases_4a)
        c = cases_4a(i);
        b0 = beta_star + deg2rad(double(c.d_beta0_deg));
        x0 = [V_star * cos(b0); V_star * sin(b0); r_star + double(c.d_r0_rad_s); ...
              double(c.d_er0_m); deg2rad(double(c.d_echi0_deg))];
        [m, ~] = run_and_log('exp04a', char(c.id), x0, struct('mu_scale', 1.0), true, 0.0);
        res_4a{i} = m;
        fprintf('  %-18s | surv=%d rec=%d T_rec=%.2fs | SS RMSE: beta=%.4f deg, er=%.4f m, r=%.4f | mean=%.4f ms\n', ...
            char(c.id), m.recovery_and_survival.survived, m.recovery_and_survival.recovered, ...
            m.recovery_and_survival.T_rec_s, m.attitude_and_speed_tracking.beta_rmse_deg, ...
            m.path_tracking.e_r_rmse_m, m.attitude_and_speed_tracking.r_rmse_rad_s, ...
            m.compute_time.step_time_mean_ms);
    end

    % 2. Exp 4B: Radial Offset Recovery (2 cases)
    fprintf('\n--- [%s] Exp 4B: Radial Offset Recovery (+/-3.0 m) ---\n', ab);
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

    % 3. Exp 5B: Mid-run Impulsive Disturbances (2 cases)
    fprintf('\n--- [%s] Exp 5B: Mid-Run Impulses (t = 5.0 s) ---\n', ab);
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

    % 4. Exp 6A: Constant Road Friction Mismatch (6 cases)
    fprintf('\n--- [%s] Exp 6A: Constant Friction Mismatch ---\n', ab);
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

    % 5. Exp 6B: Mid-run Low-Mu Patch
    fprintf('\n--- [%s] Exp 6B: Mid-Run Low-Mu Patch ([6.0, 7.5] s, mu=0.70) ---\n', ab);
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

    % 6. Exp 6C: Per-axle Localized Pothole Drop (2 cases)
    fprintf('\n--- [%s] Exp 6C: Per-Axle Localized Pothole / Grip Drop ---\n', ab);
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

    % 7. Exp 5A: 13x13 = 169-point 2D RoA Grid
    fprintf('\n--- [%s] Exp 5A: 13x13 (169-point) 2D RoA Grid Sweep ---\n', ab);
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
                'controller_id', ab, 'experiment_id', 'exp05a', ...
                'case_id', sprintf('pt_%03d', idx_pt), ...
                'solver_backend', 'pytorch_exported', ...
                'seed', cfg.seed, 'rl_training_cost', cfg.training_cost, ...
                't_ref_s', 0.0));

            nc = sim_pt.n_ctrl_exec;
            if sim_pt.terminated_early
                full_early_terms = full_early_terms + 1;
            end
            if nc > 0
                any_sat = sim_pt.sat_delta_amp(1:nc) | sim_pt.sat_delta_rate(1:nc) | ...
                          sim_pt.sat_Fx_amp(1:nc) | sim_pt.sat_Fx_rate(1:nc);
                sat_any_pct = 100.0 * mean(double(any_sat));
                all_step_ms = [all_step_ms; sim_pt.step_compute_ms(1:nc)]; %#ok<AGROW>
                total_ctrl_steps = total_ctrl_steps + nc;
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

    roa_csv_name = sprintf('exp05a_roa_grid_%s.csv', ab);
    write_roa_csv(fullfile(out_dir, roa_csv_name), roa_rows);
    if strcmp(ab, 'RL-DR-Hist')
        write_roa_csv(fullfile(out_dir, 'exp05a_roa_grid.csv'), roa_rows);
    end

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
        'controller_id', ab, ...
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
        'grid_csv', roa_csv_name);

    write_json(fullfile(out_dir, sprintf('exp05a_roa_summary_%s.json', ab)), roa_summary);
    if strcmp(ab, 'RL-DR-Hist')
        write_json(fullfile(out_dir, 'exp05a_roa_summary.json'), roa_summary);
    end

    fprintf('  [%s] Exp 5A RoA: %d/%d recovered (in-domain=%d, extrap=%d, %.2f%%), survived=%d/%d, area=%.2f/%.1f deg*rad/s (wall=%.1f s)\n', ...
        ab, n_rec, n_total, n_in_dom_rec, n_rec - n_in_dom_rec, rec_rate_pct, n_comp, n_total, roa_area, roa_domain_area, roa_wall_s);
    fprintf('  Failure breakdown: beta=%d, e_r=%d, vx=%d, unsettled=%d, solver/nonfinite=%d\n', ...
        fail_breakdown.beta_exceeded, fail_breakdown.e_r_exceeded, ...
        fail_breakdown.vx_too_low, fail_breakdown.none_survived_unsettled, ...
        fail_breakdown.nonfinite + fail_breakdown.solver_failure);

    timing_named = struct( ...
        'case_count', double(named_case_count), ...
        'early_terminations', double(named_early_terms), ...
        'total_ctrl_steps', double(named_ctrl_steps), ...
        'step_time_mean_ms', mean(named_step_ms), ...
        'step_time_median_ms', median(named_step_ms), ...
        'step_time_p95_ms', base_percentile(named_step_ms, 95.0), ...
        'step_time_max_ms', max(named_step_ms), ...
        'overrun_ratio_gt_Ts', mean(double(named_step_ms > 1000.0 * Ts_ctrl)));

    timing_agg = struct( ...
        'case_count', double(named_case_count + n_total), ...
        'early_terminations', double(full_early_terms), ...
        'total_ctrl_steps', double(total_ctrl_steps), ...
        'step_time_mean_ms', mean(all_step_ms), ...
        'step_time_median_ms', median(all_step_ms), ...
        'step_time_p95_ms', base_percentile(all_step_ms, 95.0), ...
        'step_time_max_ms', max(all_step_ms), ...
        'overrun_ratio_gt_Ts', mean(double(all_step_ms > 1000.0 * Ts_ctrl)));

    fprintf('  [%s] CPU step time | Named (%d cases, %d steps): mean=%.4f ms, p95=%.4f ms | Full (%d cases, %d steps): mean=%.4f ms, p95=%.4f ms\n', ...
        ab, named_case_count, named_ctrl_steps, timing_named.step_time_mean_ms, timing_named.step_time_p95_ms, ...
        named_case_count + n_total, total_ctrl_steps, timing_agg.step_time_mean_ms, timing_agg.step_time_p95_ms);

    ab_entry = struct();
    ab_entry.controller_id = ab;
    ab_entry.solver_backend = 'pytorch_exported';
    ab_entry.K_hist = cfg.K_hist;
    ab_entry.obs_dim = cfg.obs_dim;
    ab_entry.hidden_size = cfg.hidden_size;
    ab_entry.seed = cfg.seed;
    ab_entry.rl_training_cost = cfg.training_cost;
    ab_entry.pytorch_matlab_parity = parity_res;
    ab_entry.exp04a = [res_4a{:}];
    ab_entry.exp04b = [res_4b{:}];
    ab_entry.exp05a = roa_summary;
    ab_entry.exp05b = [res_5b{:}];
    ab_entry.exp06a = [res_6a{:}];
    ab_entry.exp06b = res_6b;
    ab_entry.exp06c = [res_6c{:}];
    ab_entry.named_suite_compute_time = timing_named;
    ab_entry.aggregate_compute_time = timing_agg;
end

function parity = compute_policy_parity(ctrl_fn, cs0, raw_ref)
ref_x5     = double(raw_ref.ref_x5);
ref_u_prev = double(raw_ref.ref_u_prev);
ref_reset  = double(raw_ref.ref_reset(:));
ref_obs    = double(raw_ref.ref_obs_flat);
ref_u_f64  = double(raw_ref.ref_u_cmd_f64);
ref_u_f32  = double(raw_ref.ref_u_cmd_f32);
n_ref = size(ref_x5, 1);

cs = cs0;
max_obs_err = 0.0;
max_u_err_f64 = 0.0;
max_delta_err_f64_rad = 0.0;
max_Fx_err_f64_N = 0.0;
max_u_err_f32 = 0.0;
max_delta_err_f32_rad = 0.0;
max_Fx_err_f32_N = 0.0;
for i = 1:n_ref
    if ref_reset(i) > 0.5
        cs = cs0;
    end
    [u_m, cs, ~] = ctrl_fn(ref_x5(i, :).', ref_u_prev(i, :).', (i - 1) * 0.02, cs);
    u_m = u_m(:);
    du_f64 = abs(u_m - ref_u_f64(i, :).');
    du_f32 = abs(u_m - ref_u_f32(i, :).');
    max_obs_err = max(max_obs_err, max(abs(cs.obs_buf(:) - ref_obs(i, :).')));
    max_u_err_f64 = max(max_u_err_f64, max(du_f64));
    max_delta_err_f64_rad = max(max_delta_err_f64_rad, du_f64(1));
    max_Fx_err_f64_N = max(max_Fx_err_f64_N, du_f64(2));
    max_u_err_f32 = max(max_u_err_f32, max(du_f32));
    max_delta_err_f32_rad = max(max_delta_err_f32_rad, du_f32(1));
    max_Fx_err_f32_N = max(max_Fx_err_f32_N, du_f32(2));
end
parity = struct( ...
    'num_vectors', double(n_ref), ...
    'rollout_dtype', 'float32_actor_on_float64_physics', ...
    'export_dtype', 'float64', ...
    'max_obs_err_f64', max_obs_err, ...
    'max_u_err_f64', max_u_err_f64, ...
    'max_delta_err_f64_rad', max_delta_err_f64_rad, ...
    'max_delta_err_f64_deg', rad2deg(max_delta_err_f64_rad), ...
    'max_Fx_r_err_f64_N', max_Fx_err_f64_N, ...
    'max_u_err_f32', max_u_err_f32, ...
    'max_delta_err_f32_rad', max_delta_err_f32_rad, ...
    'max_delta_err_f32_deg', rad2deg(max_delta_err_f32_rad), ...
    'max_Fx_r_err_f32_N', max_Fx_err_f32_N, ...
    'passed_tol_1e6', logical(max_u_err_f64 < 1e-6));
end

function write_roa_csv(csv_path, rows)
fid = fopen(csv_path, 'w');
assert(fid > 0, 'run_exp07_rl:OpenFailed', 'Cannot open CSV: %s', csv_path);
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
assert(fid > 0, 'run_exp07_rl:OpenFailed', 'Cannot open JSON: %s', json_path);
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
