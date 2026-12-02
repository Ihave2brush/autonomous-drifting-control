function summary = run_exp09_toolbox_audit(opts)
%RUN_EXP09_TOOLBOX_AUDIT DOC-03 Sec. 4.7 Cross-Verification: Base MATLAB vs Official MathWorks Toolboxes.
%
% Compares our self-contained Base MATLAB solvers against official MathWorks
% Control System Toolbox (dlqr), Optimization Toolbox (fsolve, quadprog), and
% Model Predictive Control Toolbox (nlmpc) under the exact same frozen
% vehicle_params.json, test_protocol.json, equilibrium_spec.json, and
% tier1_weights.json specifications.
%
% Outputs:
%   results/exp09_toolbox_audit/toolbox_audit_summary.json

if nargin < 1 || isempty(opts)
    opts = struct();
end

root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(root, 'config'));
addpath(fullfile(root, 'models'));
addpath(fullfile(root, 'eval'));
addpath(fullfile(root, 'controllers'));
addpath(fullfile(root, 'controllers', 'generated'));

out_dir = fullfile(root, 'results', 'exp09_toolbox_audit');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

% Verify official toolboxes
assert(exist('fsolve', 'file') == 2, 'Optimization Toolbox (fsolve) required.');
assert(exist('dlqr', 'file') == 2, 'Control System Toolbox (dlqr) required.');
assert(exist('quadprog', 'file') == 2, 'Optimization Toolbox (quadprog) required.');
assert(exist('nlmpc', 'file') == 2 || exist('nlmpc', 'file') == 6, 'MPC Toolbox (nlmpc) required.');

params   = load_vehicle_params(fullfile(root, 'config', 'vehicle_params.json'));
protocol = jsondecode(fileread(fullfile(root, 'config', 'test_protocol.json')));
eq_spec  = jsondecode(fileread(fullfile(root, 'config', 'equilibrium_spec.json')));
weights  = jsondecode(fileread(fullfile(root, 'config', 'tier1_weights.json')));

eq_d    = eq_spec.nominal.drift;
x5_star = double(eq_d.x5_star(:));
u_star  = double(eq_d.u_star(:));
R_star  = double(eq_d.R_m);
V_star  = double(eq_d.V_m_s);
Ts      = double(eq_d.Ts_s);

Q5 = double(weights.Q_5);
R  = double(weights.R);
P5 = double(weights.P_5);
Np = double(weights.N_p);

fprintf('======================================================================\n');
fprintf('  DOC-03 Sec. 4.7: Base MATLAB vs Official MathWorks Toolbox Audit\n');
fprintf('  Nominal: R*=%.1f m, V*=%.1f m/s, Ts=%.3f s, Np=%d\n', R_star, V_star, Ts, Np);
fprintf('======================================================================\n\n');

summary = struct();
summary.timestamp_utc = char(datetime('now', 'TimeZone', 'UTC', 'Format', 'yyyy-MM-dd''T''HH:mm:ss''Z'''));
summary.matlab_version = version;

% =========================================================================
% 1. Equilibrium Solver (S3): Damped Newton+Symbolic vs Official fsolve
% =========================================================================
fprintf('[1/4] Equilibrium Solver: solve_equilibrium (base_matlab vs fsolve)...\n');
eq_base = solve_equilibrium(V_star, R_star, params, struct('solver_backend', 'base_matlab'));
eq_mw   = solve_equilibrium(V_star, R_star, params, struct('solver_backend', 'mathworks_toolbox'));

n_bench_eq = 10;
t_eq_base = zeros(n_bench_eq, 1);
t_eq_mw   = zeros(n_bench_eq, 1);
for k = 1:n_bench_eq
    t0 = tic; solve_equilibrium(V_star, R_star, params, struct('solver_backend', 'base_matlab')); t_eq_base(k) = toc(t0)*1000;
    t0 = tic; solve_equilibrium(V_star, R_star, params, struct('solver_backend', 'mathworks_toolbox')); t_eq_mw(k) = toc(t0)*1000;
end

d_x3_eq = max(abs(eq_base.drift.x3_star(:) - eq_mw.drift.x3_star(:)));
d_u_eq  = max(abs(eq_base.drift.u_star(:)  - eq_mw.drift.u_star(:)));
d_beta_eq_deg  = abs(eq_base.drift.beta_deg  - eq_mw.drift.beta_deg);
d_delta_eq_deg = abs(eq_base.drift.delta_deg - eq_mw.drift.delta_deg);
d_Fx_eq_N      = abs(eq_base.drift.Fx_r_N    - eq_mw.drift.Fx_r_N);

summary.equilibrium = struct( ...
    'base_residual_inf', eq_base.drift.residual_inf, ...
    'toolbox_residual_inf', eq_mw.drift.residual_inf, ...
    'max_diff_x3', d_x3_eq, ...
    'max_diff_u', d_u_eq, ...
    'diff_beta_deg', d_beta_eq_deg, ...
    'diff_delta_deg', d_delta_eq_deg, ...
    'diff_Fx_r_N', d_Fx_eq_N, ...
    'base_time_mean_ms', mean(t_eq_base), ...
    'toolbox_time_mean_ms', mean(t_eq_mw));
fprintf('   |dx*|=%0.3e, |dbeta|=%.3e deg, |ddelta|=%.3e deg, |dFx|=%.3e N\n', ...
    d_x3_eq, d_beta_eq_deg, d_delta_eq_deg, d_Fx_eq_N);
fprintf('   res_base=%.2e, res_fsolve=%.2e | time: %.2f ms (base) vs %.2f ms (fsolve)\n\n', ...
    eq_base.drift.residual_inf, eq_mw.drift.residual_inf, mean(t_eq_base), mean(t_eq_mw));

% =========================================================================
% 2. LQR-5D Gain (S4): Base SDA DARE vs Official dlqr
% =========================================================================
fprintf('[2/4] LQR-5D Gain & Closed-Loop: solve_dare_base vs dlqr...\n');
Ad5 = double(eq_d.Ad5);
Bd5 = double(eq_d.Bd5);

[K_base, P_base, info_dare_base] = solve_dare_base(Ad5, Bd5, Q5, R, struct('solver_backend', 'base_matlab'));
[K_dlqr, P_dlqr, info_dare_mw]   = solve_dare_base(Ad5, Bd5, Q5, R, struct('solver_backend', 'mathworks_toolbox'));

d_K_abs = max(abs(K_base(:) - K_dlqr(:)));
d_K_rel = norm(K_base - K_dlqr, inf) / norm(K_dlqr, inf);
d_P_rel = norm(P_base - P_dlqr, inf) / norm(P_dlqr, inf);

n_bench_dare = 50;
t_dare_base = zeros(n_bench_dare, 1);
t_dare_mw   = zeros(n_bench_dare, 1);
for k = 1:n_bench_dare
    t0 = tic; solve_dare_base(Ad5, Bd5, Q5, R, struct('solver_backend', 'base_matlab')); t_dare_base(k) = toc(t0)*1000;
    t0 = tic; solve_dare_base(Ad5, Bd5, Q5, R, struct('solver_backend', 'mathworks_toolbox')); t_dare_mw(k) = toc(t0)*1000;
end

[fn_lqr_b, st_lqr_b] = lqr_controller('5d', struct('solver_backend', 'base_matlab'));
[fn_lqr_m, st_lqr_m] = lqr_controller('5d', struct('solver_backend', 'mathworks_toolbox'));

[lqr_exp4_diff, lqr_t_b, lqr_t_m] = compare_exp4_pair(fn_lqr_b, st_lqr_b, fn_lqr_m, st_lqr_m, params, protocol, eq_d);
[lqr_roa_b, lqr_roa_m, lqr_roa_mismatch] = compare_roa_pair(fn_lqr_b, st_lqr_b, fn_lqr_m, st_lqr_m, params, protocol, eq_d);

summary.lqr_5d = struct( ...
    'max_abs_diff_K', d_K_abs, ...
    'rel_diff_K', d_K_rel, ...
    'rel_diff_P', d_P_rel, ...
    'base_dare_res_rel', info_dare_base.riccati_residual_rel, ...
    'dlqr_dare_res_rel', info_dare_mw.riccati_residual_rel, ...
    'dare_time_base_ms', mean(t_dare_base), ...
    'dare_time_dlqr_ms', mean(t_dare_mw), ...
    'exp4_max_er_rmse_diff_m', lqr_exp4_diff.max_er_rmse_diff_m, ...
    'exp4_max_traj_er_diff_m', lqr_exp4_diff.max_traj_er_diff_m, ...
    'exp4_max_u_delta_diff_deg', lqr_exp4_diff.max_u_delta_diff_deg, ...
    'exp4_max_u_Fx_diff_N', lqr_exp4_diff.max_u_Fx_diff_N, ...
    'roa_base_recovered', lqr_roa_b, ...
    'roa_dlqr_recovered', lqr_roa_m, ...
    'roa_point_mismatch_count', lqr_roa_mismatch, ...
    'step_time_base_mean_ms', lqr_t_b.mean_ms, ...
    'step_time_dlqr_mean_ms', lqr_t_m.mean_ms);
fprintf('   rel|dK|=%.3e, rel|dP|=%.3e | Exp4 max|de_r|=%.3e m | RoA: %d vs %d /169 (mismatch=%d)\n', ...
    d_K_rel, d_P_rel, lqr_exp4_diff.max_traj_er_diff_m, lqr_roa_b, lqr_roa_m, lqr_roa_mismatch);
fprintf('   DARE time: %.3f ms (base) vs %.3f ms (dlqr) | step: %.4f vs %.4f ms\n\n', ...
    mean(t_dare_base), mean(t_dare_mw), lqr_t_b.mean_ms, lqr_t_m.mean_ms);

% =========================================================================
% 3. Linear MPC (S5): solve_qp_base (ADMM+IPM) vs Official quadprog
% =========================================================================
fprintf('[3/4] Linear MPC: solve_qp_base vs Official quadprog (Exp 4A/4B + full 169-pt RoA)...\n');
[fn_lmpc_b, st_lmpc_b] = linear_mpc(struct('solver_backend', 'base_matlab'));
[fn_lmpc_m, st_lmpc_m] = linear_mpc(struct('solver_backend', 'mathworks_toolbox'));

[lmpc_exp4_diff, lmpc_t_b, lmpc_t_m] = compare_exp4_pair(fn_lmpc_b, st_lmpc_b, fn_lmpc_m, st_lmpc_m, params, protocol, eq_d);
skip_lmpc_roa = isfield(opts, 'skip_lmpc_roa') && logical(opts.skip_lmpc_roa);
if skip_lmpc_roa
    lmpc_roa_b = NaN; lmpc_roa_m = NaN; lmpc_roa_mismatch = NaN;
    fprintf('   (skip_lmpc_roa=true: full 169-pt quadprog RoA was NOT recomputed in this run; recorded as null)\n');
else
    [lmpc_roa_b, lmpc_roa_m, lmpc_roa_mismatch] = compare_roa_pair(fn_lmpc_b, st_lmpc_b, fn_lmpc_m, st_lmpc_m, params, protocol, eq_d);
end

summary.linear_mpc = struct( ...
    'exp4_max_er_rmse_diff_m', lmpc_exp4_diff.max_er_rmse_diff_m, ...
    'exp4_max_traj_er_diff_m', lmpc_exp4_diff.max_traj_er_diff_m, ...
    'exp4_max_u_delta_diff_deg', lmpc_exp4_diff.max_u_delta_diff_deg, ...
    'exp4_max_u_Fx_diff_N', lmpc_exp4_diff.max_u_Fx_diff_N, ...
    'roa_recomputed', ~skip_lmpc_roa, ...
    'roa_base_recovered', lmpc_roa_b, ...
    'roa_quadprog_recovered', lmpc_roa_m, ...
    'roa_point_mismatch_count', lmpc_roa_mismatch, ...
    'step_time_base_mean_ms', lmpc_t_b.mean_ms, ...
    'step_time_base_p95_ms', lmpc_t_b.p95_ms, ...
    'step_time_quadprog_mean_ms', lmpc_t_m.mean_ms, ...
    'step_time_quadprog_p95_ms', lmpc_t_m.p95_ms);
fprintf('   Exp4 max|de_r|=%.3e m, |ddelta|=%.3e deg, |dFx|=%.3e N | RoA recomputed=%d (%g vs %g /169, mismatch=%g)\n', ...
    lmpc_exp4_diff.max_traj_er_diff_m, lmpc_exp4_diff.max_u_delta_diff_deg, lmpc_exp4_diff.max_u_Fx_diff_N, ...
    double(~skip_lmpc_roa), lmpc_roa_b, lmpc_roa_m, lmpc_roa_mismatch);
fprintf('   step mean/P95: %.3f / %.3f ms (base) vs %.3f / %.3f ms (quadprog)\n\n', ...
    lmpc_t_b.mean_ms, lmpc_t_b.p95_ms, lmpc_t_m.mean_ms, lmpc_t_m.p95_ms);

% =========================================================================
% 4. NMPC (S6): Adaptive RTI-SQP (base_matlab) vs (a) RTI-SQP+quadprog
%    AND (b) Official MathWorks nlmpc (MPC Toolbox / fmincon SQP)
% =========================================================================
fprintf('[4/4] NMPC: Base RTI-SQP vs (a) RTI-SQP+quadprog and (b) Official nlmpc (fmincon)...\n');
[fn_nmpc_b, st_nmpc_b] = nmpc_controller(struct('solver_backend', 'base_matlab'));
[fn_nmpc_q, st_nmpc_q] = nmpc_controller(struct('solver_backend', 'base_matlab', ...
    'qp_opts', struct('solver_backend', 'mathworks_toolbox')));

% Runtime verification that inner QP backends actually differ (guards against #1 silent overwrite)
x_probe = make_init_x5(eq_d, 3.0, 0.5, 0.0, 0.0);
[~, ~, probe_ib] = fn_nmpc_b(x_probe, u_star, 0.0, st_nmpc_b);
[~, ~, probe_iq] = fn_nmpc_q(x_probe, u_star, 0.0, st_nmpc_q);
assert(strcmpi(probe_ib.qp_solver_backend, 'base_matlab'), ...
    'Exp09Audit:BackendMismatch', 'Expected base_matlab inner QP, got %s', probe_ib.qp_solver_backend);
assert(strcmpi(probe_iq.qp_solver_backend, 'mathworks_toolbox'), ...
    'Exp09Audit:BackendMismatch', 'Expected mathworks_toolbox (quadprog) inner QP, got %s', probe_iq.qp_solver_backend);

[nmpc_qp_exp4_diff, nmpc_t_b, nmpc_t_q] = compare_exp4_pair(fn_nmpc_b, st_nmpc_b, fn_nmpc_q, st_nmpc_q, params, protocol, eq_d);
fprintf('   (a) RTI-SQP inner QP [%s vs %s]: Exp4 max|de_r|=%.3e m, |d_er_rmse|=%.3e m, |ddelta|=%.3e deg, |dFx|=%.3e N | step mean/P95: %.3f/%.3f vs %.3f/%.3f ms\n', ...
    probe_ib.qp_solver_backend, probe_iq.qp_solver_backend, ...
    nmpc_qp_exp4_diff.max_traj_er_diff_m, nmpc_qp_exp4_diff.max_er_rmse_diff_m, ...
    nmpc_qp_exp4_diff.max_u_delta_diff_deg, nmpc_qp_exp4_diff.max_u_Fx_diff_N, ...
    nmpc_t_b.mean_ms, nmpc_t_b.p95_ms, nmpc_t_q.mean_ms, nmpc_t_q.p95_ms);

[fn_nlmpc, st_nlmpc] = build_official_nlmpc(params, eq_d, Q5, R, P5, Np, Ts);

nlmpc_cases = { ...
    'c_4A_p3deg_p05m', 3.0,  0.5, 0.0, 0.0, false; ...
    'c_4B_outer_p3m',  0.0,  3.0, 0.0, 0.0, false ...
};

nlmpc_case_results = struct();
t_all_base_nmpc = [];
t_all_nlmpc     = [];
max_er_rmse_diff_nlmpc = 0.0;
max_u_delta_diff_nlmpc = 0.0;

for c = 1:size(nlmpc_cases, 1)
    cid = nlmpc_cases{c, 1};
    x0 = make_init_x5(eq_d, nlmpc_cases{c,2}, nlmpc_cases{c,3}, nlmpc_cases{c,4}, nlmpc_cases{c,5});
    sim_opts = struct('T_sim', 20.0, 'mu_scale', 1.0, 'R_star', R_star, 'u_init', u_star, 'warmup_calls', 1);
    e_opts = struct('controller_id', 'NMPC', 'experiment_id', cid, 'case_id', cid);
    if nlmpc_cases{c, 6}
        sim_opts.impulse = struct('t_s', 5.0, 'd_beta_rad', deg2rad(-12.0), 'd_r_rad_s', 0.5);
        e_opts.t_ref_s = 5.0;
    end
    fprintf('   Running official nlmpc on %s...\n', cid);
    sim_b = run_closed_loop_sim(x0, fn_nmpc_b, st_nmpc_b, params, sim_opts);
    sim_n = run_closed_loop_sim(x0, fn_nlmpc,  st_nlmpc,  params, sim_opts);
    mb = evaluate_run(sim_b, eq_d, params, protocol, e_opts);
    mn = evaluate_run(sim_n, eq_d, params, protocol, e_opts);

    er_rmse_diff = abs(mb.path_tracking.e_r_rmse_m - mn.path_tracking.e_r_rmse_m);
    if ~nlmpc_cases{c, 6}
        max_er_rmse_diff_nlmpc = max(max_er_rmse_diff_nlmpc, er_rmse_diff);
        nu = min(sim_b.n_ctrl_exec, sim_n.n_ctrl_exec);
        max_u_delta_diff_nlmpc = max(max_u_delta_diff_nlmpc, ...
            max(abs(rad2deg(sim_b.delta_applied_rad(1:nu) - sim_n.delta_applied_rad(1:nu)))));
    end

    tb_v = sim_b.step_compute_ms(1:sim_b.n_ctrl_exec);
    tn_v = sim_n.step_compute_ms(1:sim_n.n_ctrl_exec);
    t_all_base_nmpc = [t_all_base_nmpc; tb_v(:)]; %#ok<AGROW>
    t_all_nlmpc     = [t_all_nlmpc;     tn_v(:)]; %#ok<AGROW>

    nlmpc_case_results.(cid) = struct( ...
        'base_recovered', logical(mb.recovery_and_survival.recovered), ...
        'nlmpc_recovered', logical(mn.recovery_and_survival.recovered), ...
        'base_T_rec_s', mb.recovery_and_survival.T_rec_s, ...
        'nlmpc_T_rec_s', mn.recovery_and_survival.T_rec_s, ...
        'base_er_rmse_m', mb.path_tracking.e_r_rmse_m, ...
        'nlmpc_er_rmse_m', mn.path_tracking.e_r_rmse_m, ...
        'er_rmse_diff_m', er_rmse_diff, ...
        'base_max_abs_er_m', mb.path_tracking.e_r_max_abs_m, ...
        'nlmpc_max_abs_er_m', mn.path_tracking.e_r_max_abs_m, ...
        'base_delta_rate_rms_deg_s', mb.control_effort_and_smoothness.delta_rate_rms_deg_s, ...
        'nlmpc_delta_rate_rms_deg_s', mn.control_effort_and_smoothness.delta_rate_rms_deg_s, ...
        'base_step_mean_ms', mean(tb_v), ...
        'nlmpc_step_mean_ms', mean(tn_v), ...
        'nlmpc_step_p95_ms', prctile_base(tn_v, 95));
    fprintf('     -> %s: rec=(%d vs %d), T_rec=(%.2f vs %.2f s), er_rmse=(%.4f vs %.4f m), d_rate=(%.2f vs %.2f deg/s), step=(%.2f vs %.2f ms)\n', ...
        cid, mb.recovery_and_survival.recovered, mn.recovery_and_survival.recovered, ...
        mb.recovery_and_survival.T_rec_s, mn.recovery_and_survival.T_rec_s, ...
        mb.path_tracking.e_r_rmse_m, mn.path_tracking.e_r_rmse_m, ...
        mb.control_effort_and_smoothness.delta_rate_rms_deg_s, mn.control_effort_and_smoothness.delta_rate_rms_deg_s, ...
        mean(tb_v), mean(tn_v));
end

% Stratified 3x3 (9-point) single-step optimality & timing check across RoA grid
db_sub = [-20.0, 0.0, 20.0];
dr_sub = [-0.8, 0.0, 0.8];
roa9_cost_diffs = [];
roa9_u_delta_diffs = [];
roa9_nlmpc_ms = [];
roa9_base_ms = [];
fprintf('   Running stratified 3x3 (9-pt) RoA single-step parity check for official nlmpc...\n');
for i = 1:numel(db_sub)
    for j = 1:numel(dr_sub)
        x0 = make_init_x5(eq_d, db_sub(i), 0.0, dr_sub(j), 0.0);
        t0 = tic; [ub, ~, ib] = fn_nmpc_b(x0, u_star, 0.0, st_nmpc_b); tb_ms = toc(t0)*1000;
        t0 = tic; [un, ~, in] = fn_nlmpc(x0,  u_star, 0.0, st_nlmpc);  tn_ms = toc(t0)*1000;
        roa9_u_delta_diffs(end+1) = abs(rad2deg(ub(1) - un(1))); %#ok<AGROW>
        roa9_cost_diffs(end+1) = abs(ib.cost - in.cost) / max(1.0, abs(in.cost)); %#ok<AGROW>
        roa9_base_ms(end+1) = tb_ms; %#ok<AGROW>
        roa9_nlmpc_ms(end+1) = tn_ms; %#ok<AGROW>
    end
end
fprintf('   Stratified 9-pt RoA single-step: max|ddelta|=%.3f deg, med_rel_cost_diff=%.3e | mean step: %.2f vs %.2f ms\n', ...
    max(roa9_u_delta_diffs), median(roa9_cost_diffs), mean(roa9_base_ms), mean(roa9_nlmpc_ms));

summary.nmpc = struct( ...
    'rti_base_inner_qp_backend', probe_ib.qp_solver_backend, ...
    'rti_quadprog_inner_qp_backend', probe_iq.qp_solver_backend, ...
    'rti_vs_quadprog_exp4_max_er_rmse_diff_m', nmpc_qp_exp4_diff.max_er_rmse_diff_m, ...
    'rti_vs_quadprog_exp4_max_traj_er_diff_m', nmpc_qp_exp4_diff.max_traj_er_diff_m, ...
    'rti_vs_quadprog_exp4_max_u_delta_diff_deg', nmpc_qp_exp4_diff.max_u_delta_diff_deg, ...
    'rti_vs_quadprog_exp4_max_u_Fx_diff_N', nmpc_qp_exp4_diff.max_u_Fx_diff_N, ...
    'rti_base_exp4_step_mean_ms', nmpc_t_b.mean_ms, ...
    'rti_base_exp4_step_p95_ms', nmpc_t_b.p95_ms, ...
    'rti_quadprog_exp4_step_mean_ms', nmpc_t_q.mean_ms, ...
    'rti_quadprog_exp4_step_p95_ms', nmpc_t_q.p95_ms, ...
    'official_nlmpc_cases', nlmpc_case_results, ...
    'official_nlmpc_exp4_max_er_rmse_diff_m', max_er_rmse_diff_nlmpc, ...
    'official_nlmpc_exp4_max_u_delta_diff_deg', max_u_delta_diff_nlmpc, ...
    'official_nlmpc_roa9_step_max_ddelta_deg', max(roa9_u_delta_diffs), ...
    'official_nlmpc_roa9_step_med_rel_cost_diff', median(roa9_cost_diffs), ...
    'base_nmpc_step_mean_ms', mean(t_all_base_nmpc), ...
    'base_nmpc_step_p95_ms', prctile_base(t_all_base_nmpc, 95), ...
    'official_nlmpc_step_mean_ms', mean(t_all_nlmpc), ...
    'official_nlmpc_step_p95_ms', prctile_base(t_all_nlmpc, 95), ...
    'speedup_base_over_nlmpc', mean(t_all_nlmpc) / mean(t_all_base_nmpc));

json_path = fullfile(out_dir, 'toolbox_audit_summary.json');
fid = fopen(json_path, 'w');
fwrite(fid, jsonencode(summary, 'PrettyPrint', true), 'char');
fclose(fid);
fprintf('\nSaved summary to %s\n', json_path);
end

% =========================================================================
% Helpers
% =========================================================================
function x0 = make_init_x5(eq_d, d_beta_deg, e_r0, d_r0, d_echi_deg)
V = double(eq_d.V_m_s);
beta = double(eq_d.beta_rad) + deg2rad(d_beta_deg);
x0 = [V * cos(beta); V * sin(beta); double(eq_d.r_star) + d_r0; e_r0; deg2rad(d_echi_deg)];
end

function [diff_out, tb, tm] = compare_exp4_pair(fn_b, st_b, fn_m, st_m, params, protocol, eq_d)
R_star = double(eq_d.R_m);
u_star = double(eq_d.u_star(:));
cases = {};
c4a = protocol.experiments.exp04a_steady_tracking.cases;
for k = 1:numel(c4a)
    cases{end+1} = make_init_x5(eq_d, c4a(k).d_beta0_deg, c4a(k).d_er0_m, c4a(k).d_r0_rad_s, c4a(k).d_echi0_deg); %#ok<AGROW>
end
c4b = protocol.experiments.exp04b_radial_recovery.cases;
for k = 1:numel(c4b)
    cases{end+1} = make_init_x5(eq_d, c4b(k).d_beta0_deg, c4b(k).e_r0_m, c4b(k).d_r0_rad_s, c4b(k).d_echi0_deg); %#ok<AGROW>
end

max_er_rmse_diff = 0; max_traj_er_diff = 0; max_u_d_diff = 0; max_u_f_diff = 0;
base_rec_cnt = 0; mw_rec_cnt = 0;
times_b = []; times_m = [];
for k = 1:numel(cases)
    sim_opts = struct('T_sim', 20.0, 'mu_scale', 1.0, 'R_star', R_star, 'u_init', u_star, 'warmup_calls', 2);
    sb = run_closed_loop_sim(cases{k}, fn_b, st_b, params, sim_opts);
    sm = run_closed_loop_sim(cases{k}, fn_m, st_m, params, sim_opts);
    mb = evaluate_run(sb, eq_d, params, protocol, struct('controller_id','base','experiment_id','exp4','case_id',sprintf('c%d',k)));
    mm = evaluate_run(sm, eq_d, params, protocol, struct('controller_id','mw','experiment_id','exp4','case_id',sprintf('c%d',k)));
    base_rec_cnt = base_rec_cnt + double(logical(mb.recovery_and_survival.recovered));
    mw_rec_cnt   = mw_rec_cnt   + double(logical(mm.recovery_and_survival.recovered));
    max_er_rmse_diff = max(max_er_rmse_diff, abs(mb.path_tracking.e_r_rmse_m - mm.path_tracking.e_r_rmse_m));
    n_min = min(numel(sb.e_r), numel(sm.e_r));
    max_traj_er_diff = max(max_traj_er_diff, max(abs(sb.e_r(1:n_min) - sm.e_r(1:n_min))));
    nu = min(sb.n_ctrl_exec, sm.n_ctrl_exec);
    max_u_d_diff = max(max_u_d_diff, max(abs(rad2deg(sb.delta_applied_rad(1:nu) - sm.delta_applied_rad(1:nu)))));
    max_u_f_diff = max(max_u_f_diff, max(abs(sb.Fx_r_applied_N(1:nu) - sm.Fx_r_applied_N(1:nu))));
    times_b = [times_b; sb.step_compute_ms(1:sb.n_ctrl_exec)]; %#ok<AGROW>
    times_m = [times_m; sm.step_compute_ms(1:sm.n_ctrl_exec)]; %#ok<AGROW>
end
diff_out = struct('max_er_rmse_diff_m', max_er_rmse_diff, 'max_traj_er_diff_m', max_traj_er_diff, ...
    'max_u_delta_diff_deg', max_u_d_diff, 'max_u_Fx_diff_N', max_u_f_diff, ...
    'base_recovered_count', base_rec_cnt, 'toolbox_recovered_count', mw_rec_cnt, ...
    'total_cases', numel(cases));
tb = struct('mean_ms', mean(times_b), 'p95_ms', prctile_base(times_b, 95));
tm = struct('mean_ms', mean(times_m), 'p95_ms', prctile_base(times_m, 95));
end

function [rec_b, rec_m, mismatch] = compare_roa_pair(fn_b, st_b, fn_m, st_m, params, protocol, eq_d)
R_star = double(eq_d.R_m);
u_star = double(eq_d.u_star(:));
db_grid = double(protocol.experiments.exp05a_roa_grid.d_beta0_deg_grid);
dr_grid = double(protocol.experiments.exp05a_roa_grid.d_r0_rad_s_grid);
rec_b = 0; rec_m = 0; mismatch = 0;
for i = 1:numel(db_grid)
    for j = 1:numel(dr_grid)
        x0 = make_init_x5(eq_d, db_grid(i), 0.0, dr_grid(j), 0.0);
        sim_opts = struct('T_sim', 20.0, 'mu_scale', 1.0, 'R_star', R_star, 'u_init', u_star);
        sb = run_closed_loop_sim(x0, fn_b, st_b, params, sim_opts);
        sm = run_closed_loop_sim(x0, fn_m, st_m, params, sim_opts);
        mb = evaluate_run(sb, eq_d, params, protocol, struct('controller_id','base','experiment_id','5A','case_id','p'));
        mm = evaluate_run(sm, eq_d, params, protocol, struct('controller_id','mw','experiment_id','5A','case_id','p'));
        rb_ok = logical(mb.recovery_and_survival.recovered);
        rm_ok = logical(mm.recovery_and_survival.recovered);
        rec_b = rec_b + double(rb_ok);
        rec_m = rec_m + double(rm_ok);
        if rb_ok ~= rm_ok
            mismatch = mismatch + 1;
        end
    end
end
end

function [ctrl_fn, ctrl_state] = build_official_nlmpc(params, eq_d, Q5, R, P5, Np, Ts)
x5_star = double(eq_d.x5_star(:));
u_star  = double(eq_d.u_star(:));
R_star  = double(eq_d.R_m);

nlobj = nlmpc(5, 5, 2);
nlobj.Ts = Ts;
nlobj.PredictionHorizon = Np;
nlobj.ControlHorizon    = Np;
nlobj.Model.IsContinuousTime = false;
nlobj.Model.NumberOfParameters = 0;

nlobj.Model.StateFcn    = @(x, u) nmpc_disc_step(x, u, Ts, R_star);
nlobj.Jacobian.StateFcn = @(x, u) nlmpc_state_jac(x, u, Ts, R_star);

nlobj.MV(1).Min         = double(params.delta_min);
nlobj.MV(1).Max         = double(params.delta_max);
nlobj.MV(1).RateMin     = -double(params.delta_rate_max) * Ts;
nlobj.MV(1).RateMax     =  double(params.delta_rate_max) * Ts;
nlobj.MV(1).ScaleFactor = 0.6;

nlobj.MV(2).Min         = double(params.Fx_r_min);
nlobj.MV(2).Max         = double(params.Fx_r_max_nominal);
nlobj.MV(2).RateMin     = -double(params.Fx_r_rate_max) * Ts;
nlobj.MV(2).RateMax     =  double(params.Fx_r_rate_max) * Ts;
nlobj.MV(2).ScaleFactor = 8500.0;

ov_scales = [3.0, 3.0, 1.0, 3.0, 0.5];
for k_ov = 1:5
    nlobj.OV(k_ov).ScaleFactor = ov_scales(k_ov);
end

nlobj.Optimization.ReplaceStandardCost = true;
nlobj.Optimization.CustomCostFcn = @(X, U, e, data) nlmpc_quad_cost(X, U, e, x5_star, u_star, Q5, R, P5, Np);
nlobj.Jacobian.CustomCostFcn     = @(X, U, e, data) nlmpc_quad_cost_jac(X, U, e, x5_star, u_star, Q5, R, P5, Np);
nlobj.Optimization.SolverOptions.Display = 'none';
nlobj.Optimization.SolverOptions.MaxIterations = 40;
nlobj.Optimization.SolverOptions.StepTolerance = 1e-4;
nlobj.Optimization.SolverOptions.OptimalityTolerance = 1e-4;
nlobj.Optimization.UseSuboptimalSolution = true;

% Validate analytical Jacobians once at nominal equilibrium
validateFcns(nlobj, x5_star, u_star);

ctrl_state = struct('nlobj', nlobj, 'nlopt', nlmpcmoveopt(), 'u_star', u_star);
ctrl_fn = @step_official_nlmpc;

    function [u_cmd, st, info] = step_official_nlmpc(x5, u_prev, ~, st)
        [u_cmd, st.nlopt, nl_info] = nlmpcmove(st.nlobj, x5(:), u_prev(:), x5_star.', [], st.nlopt);
        u_cmd = u_cmd(:);
        info = struct( ...
            'status', double(nl_info.ExitFlag), ...
            'iterations', double(nl_info.Iterations), ...
            'solver_backend', 'mathworks_toolbox_nlmpc', ...
            'fallback_used', nl_info.ExitFlag < 0, ...
            'cost', double(nl_info.Cost));
    end
end

function [A, B] = nlmpc_state_jac(x, u, Ts, R_star)
[~, A, B] = nmpc_disc_step_jac(x, u, Ts, R_star);
end

function J = nlmpc_quad_cost(X, U, e, x_star, u_star, Q5, R, P5, Np)
J = 1e6 * (e * e);
for k = 1:Np
    dx = X(k, :).' - x_star;
    du = U(k, :).' - u_star;
    J = J + dx.' * Q5 * dx + du.' * R * du;
end
dxN = X(Np+1, :).' - x_star;
J = J + dxN.' * P5 * dxN;
end

function [G, Gmv, Ge] = nlmpc_quad_cost_jac(X, U, e, x_star, u_star, Q5, R, P5, Np)
G   = zeros(Np, 5);
Gmv = zeros(Np, 2);
for k = 1:(Np-1)
    dx = X(k+1, :).' - x_star;
    G(k, :) = (2.0 * Q5 * dx).';
end
dxN = X(Np+1, :).' - x_star;
G(Np, :) = (2.0 * P5 * dxN).';
for k = 1:Np
    du = U(k, :).' - u_star;
    Gmv(k, :) = (2.0 * R * du).';
end
Ge = 2e6 * e;
end

function v = prctile_base(x, p)
xs = sort(x(:));
n = numel(xs);
if n == 0, v = NaN; return; end
idx = max(1, min(n, ceil((p/100) * n)));
v = xs(idx);
end
