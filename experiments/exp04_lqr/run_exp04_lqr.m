function summary = run_exp04_lqr()
%RUN_EXP04_LQR Execute Tier 1 LQR-3D & LQR-5D experiments (Exp 4A/4B, 5A/5B,
% 6A/6B) + Simulink closed-loop cross-check using the unified Wave 2 harness.
%
% Reads frozen config/vehicle_params.json, config/test_protocol.json (v1.1),
% config/equilibrium_spec.json (v1.0), and config/tier1_weights.json (v1.0).
% Outputs standardized CSVs, metrics JSONs, RoA grid CSV/JSON, and summary JSON
% under results/exp04_lqr/.

root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(root, 'models'), fullfile(root, 'eval'), ...
        fullfile(root, 'controllers'), fullfile(root, 'simulink'));

params = load_vehicle_params(fullfile(root, 'config', 'vehicle_params.json'));
proto  = jsondecode(fileread(fullfile(root, 'config', 'test_protocol.json')));
spec   = jsondecode(fileread(fullfile(root, 'config', 'equilibrium_spec.json')));
wcfg   = jsondecode(fileread(fullfile(root, 'config', 'tier1_weights.json')));

out_dir = fullfile(root, 'results', 'exp04_lqr');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

eq = spec.nominal.drift;
x5_star   = double(eq.x5_star(:));
u_star    = double(eq.u_star(:));
V_star    = double(eq.V_m_s);
R_star    = double(eq.R_m);
beta_star = double(eq.beta_rad);
r_star    = double(eq.r_star);
T_sim     = double(proto.simulation.T_sim);
dt_sim    = double(proto.simulation.dt_sim);
Ts_ctrl   = double(proto.simulation.Ts_ctrl);

[fn3, st3, cfg3] = lqr_controller('3d');
[fn5, st5, cfg5] = lqr_controller('5d');

fprintf('\n=== Tier 1 LQR-3D & LQR-5D Benchmark Suite ===\n');
fprintf('Nominal drift target: R*=%.1f m, V*=%.2f m/s, beta*=%.3f deg, delta*=%.3f deg, Fx*=%.1f N\n', ...
    R_star, V_star, rad2deg(beta_star), rad2deg(u_star(1)), u_star(2));
fprintf('LQR-3D DARE res=%.2e, max|eig(Ad3-Bd3*K3)|=%.5f\n', ...
    cfg3.dare_info.riccati_residual_rel, cfg3.dare_info.max_abs_cl_eig);
fprintf('LQR-5D DARE res=%.2e, max|eig(Ad5-Bd5*K5)|=%.5f\n', ...
    cfg5.dare_info.riccati_residual_rel, cfg5.dare_info.max_abs_cl_eig);

all_lqr5_times_ms = [];
full_lqr5_times_ms = [];
lqr5_named_early_terms = 0;
lqr5_roa_early_terms = 0;
all_lqr3_times_ms = [];

% =========================================================================
% 1. Exp 4A: Small-perturbation steady-state tracking (4 cases)
% =========================================================================
fprintf('\n--- Exp 4A: Steady-State Tracking (4 cases, t in [5, 20] s) ---\n');
c4a = proto.experiments.exp04a_steady_tracking.cases;
exp4a_lqr3 = cell(numel(c4a), 1);
exp4a_lqr5 = cell(numel(c4a), 1);

for k = 1:numel(c4a)
    ck = c4a(k);
    b0 = beta_star + deg2rad(double(ck.d_beta0_deg));
    x0 = [V_star * cos(b0); V_star * sin(b0); r_star + double(ck.d_r0_rad_s); ...
          double(ck.d_er0_m); deg2rad(double(ck.d_echi0_deg))];

    % LQR-3D
    sim3 = run_closed_loop_sim(x0, fn3, st3, params, struct( ...
        'T_sim', T_sim, 'R_star', R_star, 'u_init', u_star, 'warmup_calls', 5));
    m3 = evaluate_run(sim3, spec, params, proto, struct( ...
        'controller_id', 'LQR-3D', 'experiment_id', 'exp04a', 'case_id', char(ck.id)));
    save_run_outputs(sim3, m3, out_dir, sprintf('LQR-3D_%s', char(ck.id)));
    exp4a_lqr3{k} = m3;
    all_lqr3_times_ms = [all_lqr3_times_ms; sim3.step_compute_ms(1:sim3.n_ctrl_exec)]; %#ok<AGROW>

    % LQR-5D
    sim5 = run_closed_loop_sim(x0, fn5, st5, params, struct( ...
        'T_sim', T_sim, 'R_star', R_star, 'u_init', u_star, 'warmup_calls', 5));
    m5 = evaluate_run(sim5, spec, params, proto, struct( ...
        'controller_id', 'LQR-5D', 'experiment_id', 'exp04a', 'case_id', char(ck.id)));
    save_run_outputs(sim5, m5, out_dir, sprintf('LQR-5D_%s', char(ck.id)));
    exp4a_lqr5{k} = m5;
    all_lqr5_times_ms = [all_lqr5_times_ms; sim5.step_compute_ms(1:sim5.n_ctrl_exec)]; %#ok<AGROW>

    fprintf('  %s | LQR-3D: e_b=%.4fd e_r=%.3fm surv=%d | LQR-5D: e_b=%.4fd e_r=%.4fm e_r_max=%.3fm T_rec=%.2fs\n', ...
        char(ck.id), ...
        m3.attitude_and_speed_tracking.beta_rmse_deg, m3.path_tracking.e_r_rmse_m, m3.recovery_and_survival.survived, ...
        m5.attitude_and_speed_tracking.beta_rmse_deg, m5.path_tracking.e_r_rmse_m, ...
        m5.path_tracking.e_r_ss_max_abs_m, m5.recovery_and_survival.T_rec_s);
end

% =========================================================================
% 2. Exp 4B: Large radial offset recovery (e_r0 = +3.0 m, -3.0 m)
% =========================================================================
fprintf('\n--- Exp 4B: Large Radial Offset Recovery (LQR-3D vs LQR-5D) ---\n');
c4b = proto.experiments.exp04b_radial_recovery.cases;
exp4b_lqr3_std  = cell(numel(c4b), 1);
exp4b_lqr3_diag = cell(numel(c4b), 1);
exp4b_lqr5      = cell(numel(c4b), 1);

for k = 1:numel(c4b)
    ck = c4b(k);
    x0 = [x5_star(1:3); double(ck.e_r0_m); deg2rad(double(ck.d_echi0_deg))];

    % LQR-3D standard protocol (enforce_er_termination = true)
    sim3s = run_closed_loop_sim(x0, fn3, st3, params, struct( ...
        'T_sim', T_sim, 'R_star', R_star, 'u_init', u_star, 'warmup_calls', 5, ...
        'enforce_er_termination', true));
    m3s = evaluate_run(sim3s, spec, params, proto, struct( ...
        'controller_id', 'LQR-3D', 'experiment_id', 'exp04b', 'case_id', char(ck.id)));
    save_run_outputs(sim3s, m3s, out_dir, sprintf('LQR-3D_%s', char(ck.id)));
    exp4b_lqr3_std{k} = m3s;

    % LQR-3D full 20 s diagnostic (enforce_er_termination = false) for Fig. 3 center-drift plot
    sim3d = run_closed_loop_sim(x0, fn3, st3, params, struct( ...
        'T_sim', T_sim, 'R_star', R_star, 'u_init', u_star, 'warmup_calls', 5, ...
        'enforce_er_termination', false));
    m3d = evaluate_run(sim3d, spec, params, proto, struct( ...
        'controller_id', 'LQR-3D-diag', 'experiment_id', 'exp04b', 'case_id', char(ck.id)));
    save_run_outputs(sim3d, m3d, out_dir, sprintf('LQR-3D_diag_%s', char(ck.id)));
    exp4b_lqr3_diag{k} = m3d;

    % LQR-5D standard
    sim5 = run_closed_loop_sim(x0, fn5, st5, params, struct( ...
        'T_sim', T_sim, 'R_star', R_star, 'u_init', u_star, 'warmup_calls', 5));
    m5 = evaluate_run(sim5, spec, params, proto, struct( ...
        'controller_id', 'LQR-5D', 'experiment_id', 'exp04b', 'case_id', char(ck.id)));
    save_run_outputs(sim5, m5, out_dir, sprintf('LQR-5D_%s', char(ck.id)));
    exp4b_lqr5{k} = m5;
    all_lqr5_times_ms = [all_lqr5_times_ms; sim5.step_compute_ms(1:sim5.n_ctrl_exec)]; %#ok<AGROW>

    fprintf('  %s (e_r0=%+.1fm) | LQR-3D diag: final e_r=%+.2fm max|e_r|=%.2fm rec=%d | LQR-5D: T_rec=%.2fs ss_e_r=%.4fm rec=%d\n', ...
        char(ck.id), double(ck.e_r0_m), sim3d.e_r(end), max(abs(sim3d.e_r)), m3d.recovery_and_survival.recovered, ...
        m5.recovery_and_survival.T_rec_s, m5.path_tracking.e_r_rmse_m, m5.recovery_and_survival.recovered);
end

% =========================================================================
% 3. Exp 5A: 13x13 = 169-point 2D RoA Grid (LQR-5D)
% =========================================================================
fprintf('\n--- Exp 5A: 13x13 (169-pt) 2D RoA Grid Sweep (LQR-5D) ---\n');
e5a = proto.experiments.exp05a_roa_grid;
db_grid = double(e5a.d_beta0_deg_grid(:)).';
dr_grid = double(e5a.d_r0_rad_s_grid(:)).';
n_db = numel(db_grid);
n_dr = numel(dr_grid);
n_tot = n_db * n_dr;

roa_rows = repmat(struct( ...
    'd_beta0_deg', 0.0, 'd_r0_rad_s', 0.0, 'recovered', 0, 'completed', 0, ...
    'T_rec_s', NaN, 'termination_reason', 'none', ...
    'max_abs_e_beta_deg', NaN, 'max_abs_e_r_m', NaN, ...
    'sat_ratio_any_pct', NaN, 'alpha_r_extrap_ratio', NaN), n_tot, 1);

idx_pt = 0;
n_rec = 0;
n_surv = 0;
fail_counts = struct('none', 0, 'beta_exceeded', 0, 'e_r_exceeded', 0, ...
    'vx_too_low', 0, 'nonfinite', 0, 'solver_failure', 0, 'not_settled', 0);

for ir = 1:n_dr
    for ib = 1:n_db
        idx_pt = idx_pt + 1;
        db_deg = db_grid(ib);
        dr_val = dr_grid(ir);
        b0 = beta_star + deg2rad(db_deg);
        x0 = [V_star * cos(b0); V_star * sin(b0); r_star + dr_val; 0.0; 0.0];

        sim_g = run_closed_loop_sim(x0, fn5, st5, params, struct( ...
            'T_sim', T_sim, 'R_star', R_star, 'u_init', u_star));
        mg = evaluate_run(sim_g, spec, params, proto, struct( ...
            'controller_id', 'LQR-5D', 'experiment_id', 'exp05a', ...
            'case_id', sprintf('r%02d_b%02d', ir, ib)));

        rec_i  = mg.recovery_and_survival.recovered;
        surv_i = mg.recovery_and_survival.survived;
        treason = char(mg.recovery_and_survival.termination_reason);

        n_rec = n_rec + double(rec_i);
        n_surv = n_surv + double(surv_i);
        if rec_i
            fail_counts.none = fail_counts.none + 1;
        elseif surv_i
            fail_counts.not_settled = fail_counts.not_settled + 1;
        elseif isfield(fail_counts, treason)
            fail_counts.(treason) = fail_counts.(treason) + 1;
        end

        n_c = max(sim_g.n_ctrl_exec, 1);
        if sim_g.n_ctrl_exec > 0
            full_lqr5_times_ms = [full_lqr5_times_ms; sim_g.step_compute_ms(1:sim_g.n_ctrl_exec)]; %#ok<AGROW>
        end
        if sim_g.terminated_early
            lqr5_roa_early_terms = lqr5_roa_early_terms + 1;
        end
        any_sat = sim_g.sat_delta_amp(1:n_c) | sim_g.sat_delta_rate(1:n_c) | ...
                  sim_g.sat_Fx_amp(1:n_c)    | sim_g.sat_Fx_rate(1:n_c);

        roa_rows(idx_pt).d_beta0_deg = db_deg;
        roa_rows(idx_pt).d_r0_rad_s  = dr_val;
        roa_rows(idx_pt).recovered   = double(rec_i);
        roa_rows(idx_pt).completed   = double(surv_i);
        roa_rows(idx_pt).T_rec_s     = mg.recovery_and_survival.T_rec_s;
        roa_rows(idx_pt).termination_reason = treason;
        roa_rows(idx_pt).max_abs_e_beta_deg = mg.attitude_and_speed_tracking.beta_max_abs_err_deg;
        roa_rows(idx_pt).max_abs_e_r_m      = mg.path_tracking.e_r_max_abs_m;
        roa_rows(idx_pt).sat_ratio_any_pct  = 100.0 * mean(double(any_sat));
        roa_rows(idx_pt).alpha_r_extrap_ratio = mg.tire_domain_telemetry.alpha_r_extrap_ratio;
    end
end

roa_pct = 100.0 * n_rec / n_tot;
[roa_area, roa_domain_area] = compute_roa_area_trapz(db_grid, dr_grid, [roa_rows.recovered]);
n_in_dom_rec = sum(([roa_rows.recovered] > 0.5) & ([roa_rows.alpha_r_extrap_ratio] <= 1e-12));

% Save exp05a_roa_grid.csv (exact column list for plot_roa_2d.m & audit)
roa_csv_path = fullfile(out_dir, 'exp05a_roa_grid.csv');
write_roa_csv(roa_csv_path, roa_rows);

roa_summary = struct();
roa_summary.schema_version = '1.1';
roa_summary.controller_id = 'LQR-5D';
roa_summary.experiment_id = 'exp05a';
roa_summary.solver_backend = 'base_matlab';
roa_summary.grid_dims = [n_db, n_dr];
roa_summary.d_beta0_deg_grid = db_grid;
roa_summary.d_r0_rad_s_grid = dr_grid;
roa_summary.roa_success_count = n_rec;
roa_summary.roa_in_domain_success_count = double(n_in_dom_rec);
roa_summary.roa_extrap_success_count = double(n_rec - n_in_dom_rec);
roa_summary.roa_survived_count = n_surv;
roa_summary.roa_total_points = n_tot;
roa_summary.roa_success_rate_pct = roa_pct;
roa_summary.roa_area_deg_rad_s = roa_area;
roa_summary.roa_domain_area_deg_rad_s = roa_domain_area;
roa_summary.failure_mode_breakdown = fail_counts;
roa_summary.grid_csv = 'exp05a_roa_grid.csv';
write_json_file(fullfile(out_dir, 'exp05a_roa_summary.json'), roa_summary);

fprintf('  LQR-5D 2D RoA: %d / %d recovered (in-domain=%d, extrap=%d, %.2f%%), survived=%d/%d, Area=%.2f/%.1f deg*rad/s\n', ...
    n_rec, n_tot, n_in_dom_rec, n_rec - n_in_dom_rec, roa_pct, n_surv, n_tot, roa_area, roa_domain_area);
fprintf('  Failures: beta_exceeded=%d, e_r_exceeded=%d, vx_too_low=%d, not_settled=%d\n', ...
    fail_counts.beta_exceeded, fail_counts.e_r_exceeded, fail_counts.vx_too_low, fail_counts.not_settled);

% =========================================================================
% 4. Exp 5B: Mid-run impulsive disturbances at t = 5.0 s (LQR-5D)
% =========================================================================
fprintf('\n--- Exp 5B: Mid-Run Impulsive Disturbances (t = 5.0 s, LQR-5D) ---\n');
e5b = proto.experiments.exp05b_midrun_impulse;
t_imp = double(e5b.t_impulse_s);
exp5b_lqr5 = cell(numel(e5b.cases), 1);

for k = 1:numel(e5b.cases)
    ck = e5b.cases(k);
    sim_i = run_closed_loop_sim(x5_star, fn5, st5, params, struct( ...
        'T_sim', T_sim, 'R_star', R_star, 'u_init', u_star, 'warmup_calls', 5, ...
        'impulse', struct('t_s', t_imp, 'd_beta_deg', double(ck.d_beta_deg), ...
                          'd_r_rad_s', double(ck.d_r_rad_s))));
    mi = evaluate_run(sim_i, spec, params, proto, struct( ...
        'controller_id', 'LQR-5D', 'experiment_id', 'exp05b', ...
        'case_id', char(ck.id), 't_ref_s', t_imp));
    save_run_outputs(sim_i, mi, out_dir, sprintf('LQR-5D_5B_%s', char(ck.id)));
    exp5b_lqr5{k} = mi;
    all_lqr5_times_ms = [all_lqr5_times_ms; sim_i.step_compute_ms(1:sim_i.n_ctrl_exec)]; %#ok<AGROW>

    fprintf('  %s: rec=%d surv=%d T_rec=%.2fs max|e_beta|=%.2fd max|e_r|=%.2fm term=%s\n', ...
        char(ck.id), mi.recovery_and_survival.recovered, mi.recovery_and_survival.survived, ...
        mi.recovery_and_survival.T_rec_s, mi.attitude_and_speed_tracking.beta_max_abs_err_deg, ...
        mi.path_tracking.e_r_max_abs_m, char(mi.recovery_and_survival.termination_reason));
end

% =========================================================================
% 5. Exp 6A: Constant friction mismatch (primary + diagnostic scales)
% =========================================================================
fprintf('\n--- Exp 6A: Constant Friction Mismatch (LQR-5D) ---\n');
e6a = proto.experiments.exp06a_mu_mismatch;
mu_primary = double(e6a.mu_scale_values(:)).';
mu_diag = [];
if isfield(e6a, 'diagnostic_mu_scales')
    mu_diag = double(e6a.diagnostic_mu_scales(:)).';
end
mu_all = unique([mu_primary, mu_diag]);
exp6a_lqr5 = cell(numel(mu_all), 1);

for k = 1:numel(mu_all)
    ms = mu_all(k);
    cid = sprintf('mu_%03d', round(ms * 100));
    sim_m = run_closed_loop_sim(x5_star, fn5, st5, params, struct( ...
        'T_sim', T_sim, 'R_star', R_star, 'u_init', u_star, 'mu_scale', ms, 'warmup_calls', 5));
    mm = evaluate_run(sim_m, spec, params, proto, struct( ...
        'controller_id', 'LQR-5D', 'experiment_id', 'exp06a', 'case_id', cid));
    mm.mu_scale_actual = ms;
    mm.is_primary_protocol_case = any(abs(mu_primary - ms) < 1e-9);
    save_run_outputs(sim_m, mm, out_dir, sprintf('LQR-5D_6A_%s', cid));
    exp6a_lqr5{k} = mm;
    all_lqr5_times_ms = [all_lqr5_times_ms; sim_m.step_compute_ms(1:sim_m.n_ctrl_exec)]; %#ok<AGROW>

    fprintf('  mu_scale=%.2f (primary=%d): surv=%d rec=%d term=%s ss_e_b=%.2fd ss_e_r=%.3fm max|e_r|=%.2fm\n', ...
        ms, mm.is_primary_protocol_case, mm.recovery_and_survival.survived, ...
        mm.recovery_and_survival.recovered, char(mm.recovery_and_survival.termination_reason), ...
        mm.attitude_and_speed_tracking.beta_rmse_deg, mm.path_tracking.e_r_rmse_m, ...
        mm.path_tracking.e_r_max_abs_m);
end

% =========================================================================
% 6. Exp 6B: Mid-run low-mu patch (t in [6.0, 7.5] s, mu_scale = 0.70)
% =========================================================================
fprintf('\n--- Exp 6B: Mid-Run Low-mu Patch (t in [6.0, 7.5] s, mu=0.70, LQR-5D) ---\n');
e6b = proto.experiments.exp06b_mu_step_drop;
t_drop = double(e6b.t_drop_s(:)).';
sim_6b = run_closed_loop_sim(x5_star, fn5, st5, params, struct( ...
    'T_sim', T_sim, 'R_star', R_star, 'u_init', u_star, 'warmup_calls', 5, ...
    'mu_patch', struct('t_start_s', t_drop(1), 't_end_s', t_drop(2), ...
                       'mu_scale_drop', double(e6b.mu_scale_drop), ...
                       'mu_scale_nominal', double(e6b.mu_scale_nominal))));
m_6b = evaluate_run(sim_6b, spec, params, proto, struct( ...
    'controller_id', 'LQR-5D', 'experiment_id', 'exp06b', ...
    'case_id', 'mu_drop_070', 't_ref_s', t_drop(1)));
save_run_outputs(sim_6b, m_6b, out_dir, 'LQR-5D_6B_mu_drop_070');
all_lqr5_times_ms = [all_lqr5_times_ms; sim_6b.step_compute_ms(1:sim_6b.n_ctrl_exec)];

fprintf('  Exp 6B: surv=%d rec=%d T_rec=%.2fs max|e_r|=%.3fm max|e_beta|=%.2fd term=%s\n', ...
    m_6b.recovery_and_survival.survived, m_6b.recovery_and_survival.recovered, ...
    m_6b.recovery_and_survival.T_rec_s, m_6b.path_tracking.e_r_max_abs_m, ...
    m_6b.attitude_and_speed_tracking.beta_max_abs_err_deg, ...
    char(m_6b.recovery_and_survival.termination_reason));

% =========================================================================
% 6c. Exp 6C: Per-axle localized pothole / expansion-joint drop (ADR-013)
% =========================================================================
exp6c_lqr5 = {};
if isfield(proto.experiments, 'exp06c_axle_pothole_drop')
    fprintf('\n--- Exp 6C: Per-Axle Localized Pothole / Grip Drop (LQR-5D) ---\n');
    e6c = proto.experiments.exp06c_axle_pothole_drop;
    cases6c = e6c.cases;
    n6c = numel(cases6c);
    exp6c_lqr5 = cell(n6c, 1);
    for k = 1:n6c
        if iscell(cases6c), ck = cases6c{k}; else, ck = cases6c(k); end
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
            'mu_scale_nominal', double(e6c.mu_scale_nominal));
        sim_6c = run_closed_loop_sim(x5_star, fn5, st5, params, struct( ...
            'T_sim', T_sim, 'R_star', R_star, 'u_init', u_star, 'warmup_calls', 5, ...
            'mu_axle_patch', ap));
        m_6c = evaluate_run(sim_6c, spec, params, proto, struct( ...
            'controller_id', 'LQR-5D', 'experiment_id', 'exp06c', ...
            'case_id', char(ck.id), 't_ref_s', t_ref_6c));
        save_run_outputs(sim_6c, m_6c, out_dir, sprintf('LQR-5D_%s', char(ck.id)));
        exp6c_lqr5{k} = m_6c;
        all_lqr5_times_ms = [all_lqr5_times_ms; sim_6c.step_compute_ms(1:sim_6c.n_ctrl_exec)]; %#ok<AGROW>
        fprintf('  %-22s | surv=%d rec=%d T_rec=%.2fs max|e_r|=%.3fm max|e_beta|=%.2fd term=%s\n', ...
            char(ck.id), m_6c.recovery_and_survival.survived, m_6c.recovery_and_survival.recovered, ...
            m_6c.recovery_and_survival.T_rec_s, m_6c.path_tracking.e_r_max_abs_m, ...
            m_6c.attitude_and_speed_tracking.beta_max_abs_err_deg, ...
            char(m_6c.recovery_and_survival.termination_reason));
    end
end

% =========================================================================
% 7. Simulink Closed-Loop Cross-Check of LQR-5D (e_r0 = +3.0 m, T = 5.0 s)
% =========================================================================
fprintf('\n--- Simulink Closed-Loop Cross-Check: LQR-5D (e_r0 = +3.0 m, 5.0 s) ---\n');
sl_parity = verify_lqr5_in_simulink(cfg5, params, R_star, dt_sim, Ts_ctrl, root);
fprintf('  Simulink vs MATLAB LQR-5D max 8D err = %.3e (tol < 1e-6), u_err = %.3e, sat_mismatch = %d\n', ...
    sl_parity.max_8d_state_err, sl_parity.max_u_applied_err, sl_parity.sat_flag_mismatch_steps);
assert(sl_parity.passed, 'LQR-5D Simulink closed-loop parity failed!');

% =========================================================================
% 8. Consolidate Master Tier 1 LQR Summary JSON
% =========================================================================
summary = struct();
summary.schema_version = '1.0';
summary.controller_ids = {'LQR-3D', 'LQR-5D'};
summary.solver_backend = 'base_matlab';
summary.vehicle_params_version = char(params.version);
summary.test_protocol_version = char(proto.version);
summary.equilibrium_spec_version = char(spec.version);
summary.tier1_weights_version = char(wcfg.version);
summary.matlab_version = version;
summary.hardware_cpu = exp4a_lqr5{1}.hardware_cpu;
summary.generated_utc = char(datetime('now', 'TimeZone', 'UTC', 'Format', 'yyyy-MM-dd''T''HH:mm:ss''Z'''));

summary.dare = struct( ...
    'lqr_3d_residual_rel', cfg3.dare_info.riccati_residual_rel, ...
    'lqr_3d_max_abs_cl_eig', cfg3.dare_info.max_abs_cl_eig, ...
    'lqr_5d_residual_rel', cfg5.dare_info.riccati_residual_rel, ...
    'lqr_5d_max_abs_cl_eig', cfg5.dare_info.max_abs_cl_eig);

% Count early terminations in named 17-case LQR-5D suite (#4)
named_lqr5_cells = [exp4a_lqr5(:); exp4b_lqr5(:); exp5b_lqr5(:); exp6a_lqr5(:); {m_6b}; exp6c_lqr5(:)];
lqr5_named_early_terms = sum(cellfun(@(m) double(m.recovery_and_survival.terminated_early), named_lqr5_cells));
all_186_lqr5_ms = [all_lqr5_times_ms; full_lqr5_times_ms];

summary.named_suite_compute_time = struct( ...
    'case_count', double(numel(named_lqr5_cells)), ...
    'early_terminations', double(lqr5_named_early_terms), ...
    'total_ctrl_steps', double(numel(all_lqr5_times_ms)), ...
    'step_time_mean_ms', mean(all_lqr5_times_ms), ...
    'step_time_median_ms', median(all_lqr5_times_ms), ...
    'step_time_p95_ms', base_percentile(all_lqr5_times_ms, 95.0), ...
    'step_time_max_ms', max(all_lqr5_times_ms), ...
    'overrun_ratio_gt_Ts', mean(double(all_lqr5_times_ms > 1000.0 * Ts_ctrl)));

summary.full_benchmark_compute_time = struct( ...
    'case_count', double(numel(named_lqr5_cells) + n_tot), ...
    'early_terminations', double(lqr5_named_early_terms + lqr5_roa_early_terms), ...
    'total_ctrl_steps', double(numel(all_186_lqr5_ms)), ...
    'step_time_mean_ms', mean(all_186_lqr5_ms), ...
    'step_time_median_ms', median(all_186_lqr5_ms), ...
    'step_time_p95_ms', base_percentile(all_186_lqr5_ms, 95.0), ...
    'step_time_max_ms', max(all_186_lqr5_ms), ...
    'overrun_ratio_gt_Ts', mean(double(all_186_lqr5_ms > 1000.0 * Ts_ctrl)));

summary.compute_time_aggregate_ms = struct( ...
    'lqr_5d_num_steps', numel(all_lqr5_times_ms), ...
    'lqr_5d_mean_ms', mean(all_lqr5_times_ms), ...
    'lqr_5d_median_ms', median(all_lqr5_times_ms), ...
    'lqr_5d_p95_ms', base_percentile(all_lqr5_times_ms, 95.0), ...
    'lqr_5d_max_ms', max(all_lqr5_times_ms), ...
    'lqr_3d_mean_ms', mean(all_lqr3_times_ms), ...
    'lqr_3d_median_ms', median(all_lqr3_times_ms), ...
    'lqr_3d_p95_ms', base_percentile(all_lqr3_times_ms, 95.0), ...
    'lqr_3d_max_ms', max(all_lqr3_times_ms));

summary.exp04a_lqr3 = [exp4a_lqr3{:}];
summary.exp04a_lqr5 = [exp4a_lqr5{:}];
summary.exp04b_lqr3_std = [exp4b_lqr3_std{:}];
summary.exp04b_lqr3_diag = [exp4b_lqr3_diag{:}];
summary.exp04b_lqr5 = [exp4b_lqr5{:}];
summary.exp05a_roa = roa_summary;
summary.exp05b_lqr5 = [exp5b_lqr5{:}];
summary.exp06a_lqr5 = [exp6a_lqr5{:}];
summary.exp06b_lqr5 = m_6b;
if ~isempty(exp6c_lqr5)
    summary.exp06c_lqr5 = [exp6c_lqr5{:}];
end
summary.simulink_lqr5_parity = sl_parity;

sum_path = fullfile(out_dir, 'lqr_tier1_summary.json');
write_json_file(sum_path, summary);
fprintf('\nSaved LQR Tier 1 summary: %s\n', sum_path);
end

% =========================================================================
% Simulink Closed-Loop Cross-Check for Frozen LQR-5D Gain
% =========================================================================
function sl = verify_lqr5_in_simulink(cfg5, params, R_star, dt_sim, Ts_ctrl, root)
slx_path = fullfile(root, 'simulink', 'drift_eval_harness.slx');
assert(exist(slx_path, 'file') == 4, 'Missing Simulink harness: %s', slx_path);

T_cl = 5.0;
x0_5d = [cfg5.x5_star(1:3); 3.0; 0.0];
pose0 = polar_error_kinematics('polar_to_global', x0_5d(4:5), x0_5d(1:3), R_star, 0.0);
x0_8d = [x0_5d(1:3); pose0; x0_5d(4:5)];

[fn5, st5] = lqr_controller('5d');
sim_ml = run_closed_loop_sim(x0_8d, fn5, st5, params, struct( ...
    'dt_sim', dt_sim, 'Ts_ctrl', Ts_ctrl, 'T_sim', T_cl, 'R_star', R_star, ...
    'u_init', cfg5.u_star, 'enforce_termination', false, 'apply_limits', true));

p_vec = [ ...
    params.m; params.Iz; params.lf; params.lr; params.Fz_f; params.Fz_r; ...
    params.front.B; params.front.C; params.front.mu_nom; params.front.E; ...
    params.rear.B; params.rear.C; params.rear.mu_nom; params.rear.E; ...
    params.epsilon_F_ratio; params.alpha_official_max_rad; ...
    params.delta_min; params.delta_max; params.delta_rate_max; ...
    params.Fx_r_min; params.Fx_r_max_nominal; params.Fx_r_rate_max; R_star];

[~, mdl_name, ~] = fileparts(slx_path);
load_system(slx_path);
c_mdl = onCleanup(@() close_system(mdl_name, 0));

simIn = Simulink.SimulationInput(mdl_name);
pairs = { ...
    'dt_sim', dt_sim; ...
    'Ts_ctrl', Ts_ctrl; ...
    'T_sim', T_cl; ...
    'p_vec', p_vec; ...
    'x0_8d', x0_8d; ...
    'u_init', cfg5.u_star; ...
    'u_open_loop_data', [0.0, 0.0, 0.0; T_cl, 0.0, 0.0]; ...
    'mu_scale_data', [0.0, 1.0; T_cl, 1.0]; ...
    'ctrl_mode', 1.0; ...
    'enable_actuator_limits', 1.0; ...
    'x5_star', cfg5.x5_star; ...
    'u_star', cfg5.u_star; ...
    'K_lqr', cfg5.K; ...
    'impulse_cfg', [0.0; 5.0; 0.0; 0.0]};
for i = 1:size(pairs, 1)
    simIn = simIn.setVariable(pairs{i, 1}, pairs{i, 2}, 'Workspace', mdl_name);
end

simOut = sim(simIn);
x_ts = simOut.yout.getElement('x_8d').Values;
u_ts = simOut.yout.getElement('u_applied').Values;
s_ts = simOut.yout.getElement('sat_flags').Values;

t_sl = double(x_ts.Time(:));
x_sl = squeeze_to_2d(double(x_ts.Data), numel(t_sl), 8);
u_sl = squeeze_to_2d(double(u_ts.Data), numel(double(u_ts.Time(:))), 2);
s_sl = squeeze_to_2d(double(s_ts.Data), numel(double(s_ts.Time(:))), 4);

x_sl_50 = sample_at_times(t_sl, x_sl, sim_ml.t);
diff_8d = abs(x_sl_50 - sim_ml.x);
diff_8d(:, 8) = abs(polar_error_kinematics('wrap_angle', x_sl_50(:, 8) - sim_ml.x(:, 8)));
max_8d = max(diff_8d, [], 'all');

nc = sim_ml.n_ctrl_exec;
u_sl_50 = sample_at_times(double(u_ts.Time(:)), u_sl, sim_ml.t(1:nc));
s_sl_50 = sample_at_times(double(s_ts.Time(:)), s_sl, sim_ml.t(1:nc));
u_ml_50 = [sim_ml.delta_applied_rad(1:nc), sim_ml.Fx_r_applied_N(1:nc)];
s_ml_50 = double([sim_ml.sat_delta_amp(1:nc), sim_ml.sat_delta_rate(1:nc), ...
                  sim_ml.sat_Fx_amp(1:nc), sim_ml.sat_Fx_rate(1:nc)]);

u_err = max(abs(u_sl_50 - u_ml_50), [], 'all');
sat_mm = sum(any(abs(s_sl_50 - s_ml_50) > 0.5, 2));

sl = struct( ...
    'scenario', 'LQR-5D Exp 4B outer e_r0 = +3.0 m, T = 5.0 s', ...
    'max_8d_state_err', max_8d, ...
    'max_u_applied_err', u_err, ...
    'sat_flag_mismatch_steps', sat_mm, ...
    'tolerance', 1e-6, ...
    'passed', logical(max_8d < 1e-6 && u_err < 1e-10 && sat_mm == 0));
clear c_mdl;
end

function write_roa_csv(path, rows)
fid = fopen(path, 'w');
assert(fid > 0, 'Cannot open RoA CSV: %s', path);
c = onCleanup(@() fclose(fid));
fprintf(fid, 'd_beta0_deg,d_r0_rad_s,recovered,completed,T_rec_s,termination_reason,max_abs_e_beta_deg,max_abs_e_r_m,sat_ratio_any_pct,alpha_r_extrap_ratio\n');
for i = 1:numel(rows)
    r = rows(i);
    if isfinite(r.T_rec_s)
        trec_str = sprintf('%.6f', r.T_rec_s);
    else
        trec_str = 'NaN';
    end
    fprintf(fid, '%.4f,%.4f,%d,%d,%s,%s,%.6f,%.6f,%.4f,%.6f\n', ...
        r.d_beta0_deg, r.d_r0_rad_s, r.recovered, r.completed, trec_str, ...
        r.termination_reason, r.max_abs_e_beta_deg, r.max_abs_e_r_m, ...
        r.sat_ratio_any_pct, r.alpha_r_extrap_ratio);
end
end

function write_json_file(path, data)
fid = fopen(path, 'w');
assert(fid > 0, 'Cannot open JSON for writing: %s', path);
c = onCleanup(@() fclose(fid));
fwrite(fid, jsonencode(data, 'PrettyPrint', true), 'char');
end

function M = squeeze_to_2d(raw, n_time, n_dim)
sz = size(raw);
if numel(sz) == 2 && sz(1) == n_time && sz(2) == n_dim
    M = raw;
elseif numel(sz) == 2 && sz(1) == n_dim && sz(2) == n_time
    M = raw.';
elseif numel(sz) == 3 && sz(1) == n_dim && sz(2) == 1 && sz(3) == n_time
    M = reshape(raw, n_dim, n_time).';
elseif numel(sz) == 3 && sz(1) == 1 && sz(2) == n_dim && sz(3) == n_time
    M = reshape(raw, n_dim, n_time).';
else
    M = reshape(raw, n_time, n_dim);
end
end

function Y = sample_at_times(t_src, X_src, t_q)
n_q = numel(t_q);
Y = zeros(n_q, size(X_src, 2));
for i = 1:n_q
    d = abs(t_src - t_q(i));
    idx = find(d <= min(d) + 1e-12, 1, 'last');
    Y(i, :) = X_src(idx, :);
end
end

function q = base_percentile(x, p)
s = sort(x(:));
n = numel(s);
if n == 1, q = s(1); return; end
pos = 1.0 + (n - 1.0) * (p / 100.0);
lo = floor(pos); hi = ceil(pos);
if lo == hi, q = s(lo); else, q = s(lo) + (pos - lo) * (s(hi) - s(lo)); end
end
