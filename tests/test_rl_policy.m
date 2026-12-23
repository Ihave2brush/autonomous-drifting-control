function tests = test_rl_policy
%TEST_RL_POLICY Comprehensive Base-MATLAB + Simulink verification suite for
% Tier 3 exported PyTorch RL controllers (RL-Base, RL-DR, RL-DR-Hist).
%
% Verifies:
%   1. PyTorch vs Base-MATLAB inference parity < 1e-6 across all 3 ablations
%      (both .mat and .json exports, float64 reference vectors < 1e-10)
%   2. History ring buffer initialization (all K_hist slots = o_0) & shifting
%   3. Bounded smooth incremental action amplitude & rate limits
%   4. Single-step Base-MATLAB inference latency < 0.5 ms (mean & P95)
%   5. Exp 4A steady tracking & Exp 4B radial recovery for RL-DR-Hist
%   6. Simulink simulink/drift_eval_harness.slx closed-loop cross-alignment
%      against eval/run_closed_loop_sim.m (< 1e-6 max 8D state error)
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
root = fileparts(fileparts(mfilename('fullpath')));
previous = path;
addpath(fullfile(root, 'config'), fullfile(root, 'models'), ...
    fullfile(root, 'controllers'), fullfile(root, 'eval'), ...
    fullfile(root, 'simulink'));
testCase.TestData.root = root;
testCase.TestData.cleanup = onCleanup(@() path(previous));
testCase.TestData.params = load_vehicle_params(fullfile(root, 'config', 'vehicle_params.json'));
testCase.TestData.protocol = jsondecode(fileread(fullfile(root, 'config', 'test_protocol.json')));
testCase.TestData.eq_spec = jsondecode(fileread(fullfile(root, 'config', 'equilibrium_spec.json')));
testCase.TestData.ablations = {'RL-Base', 'RL-Hist', 'RL-DR', 'RL-DR-Hist'};
end

% -------------------------------------------------------------------------
% 1. PyTorch vs MATLAB Inference Parity (< 1e-6; float64 < 1e-10; JSON-first #5)
% -------------------------------------------------------------------------
function testPyTorchMatlabInferenceParityAllAblations(testCase)
root = testCase.TestData.root;
ablations = testCase.TestData.ablations;
tol = double(testCase.TestData.protocol.experiments.exp07_rl_comparison.pytorch_simulink_action_tol);

for a_idx = 1:numel(ablations)
    ab = ablations{a_idx};
    mat_path  = fullfile(root, 'results', 'exp07_rl', 'policies', sprintf('%s_policy.mat', ab));
    json_path = fullfile(root, 'results', 'exp07_rl', 'policies', sprintf('%s_policy.json', ab));
    verifyEqual(testCase, exist(json_path, 'file'), 2, sprintf('Missing tracked policy JSON %s', json_path));

    raw_json = jsondecode(fileread(json_path));
    raw = raw_json.reference_vectors;
    [ctrl_json, cs0_json, cfg_json] = rl_policy_controller(json_path);

    has_mat = (exist(mat_path, 'file') == 2);
    if has_mat
        [ctrl_mat, cs0_mat, cfg_mat] = rl_policy_controller(mat_path);
        verifyLessThan(testCase, max(abs(cfg_mat.W1 - cfg_json.W1), [], 'all'), 1e-12);
        verifyLessThan(testCase, max(abs(cfg_mat.W2 - cfg_json.W2), [], 'all'), 1e-12);
        verifyLessThan(testCase, max(abs(cfg_mat.W3 - cfg_json.W3), [], 'all'), 1e-12);
        verifyLessThan(testCase, max(abs(cfg_mat.b3 - cfg_json.b3), [], 'all'), 1e-12);
    end

    ref_x5     = double(raw.ref_x5);
    ref_u_prev = double(raw.ref_u_prev);
    ref_reset  = double(raw.ref_reset(:));
    ref_obs    = double(raw.ref_obs_flat);
    ref_u_f64  = double(raw.ref_u_cmd_f64);
    ref_u_f32  = double(raw.ref_u_cmd_f32);
    n_ref = size(ref_x5, 1);
    verifyGreaterThanOrEqual(testCase, n_ref, 50);

    cs_j = cs0_json;
    if has_mat, cs_m = cs0_mat; end
    max_obs_err = 0.0;
    max_u_err_json = 0.0;
    max_d_f64 = 0.0; max_f_f64 = 0.0;
    max_d_f32 = 0.0; max_f_f32 = 0.0;
    max_u_err_mat = 0.0;

    for i = 1:n_ref
        if ref_reset(i) > 0.5
            cs_j = cs0_json;
            if has_mat, cs_m = cs0_mat; end
        end
        x5_i = ref_x5(i, :).';
        up_i = ref_u_prev(i, :).';

        [u_j, cs_j, info_j] = ctrl_json(x5_i, up_i, (i - 1) * 0.02, cs_j);
        verifyEqual(testCase, info_j.status, 0);
        verifyEqual(testCase, info_j.solver_backend, 'pytorch_exported');
        verifyFalse(testCase, info_j.fallback_used);

        obs_err = max(abs(cs_j.obs_buf(:) - ref_obs(i, :).'));
        du64 = abs(u_j(:) - ref_u_f64(i, :).');
        du32 = abs(u_j(:) - ref_u_f32(i, :).');
        max_obs_err = max(max_obs_err, obs_err);
        max_u_err_json = max(max_u_err_json, max(du64));
        max_d_f64 = max(max_d_f64, du64(1));
        max_f_f64 = max(max_f_f64, du64(2));
        max_d_f32 = max(max_d_f32, du32(1));
        max_f_f32 = max(max_f_f32, du32(2));

        if has_mat
            [u_m, cs_m, info_m] = ctrl_mat(x5_i, up_i, (i - 1) * 0.02, cs_m);
            verifyEqual(testCase, info_m.status, 0);
            max_u_err_mat = max(max_u_err_mat, max(abs(u_m(:) - ref_u_f64(i, :).')));
        end
    end

    fprintf('  [Parity] %-10s | obs=%.2e | f64(d=%.2e rad, F=%.2e N) | f32(d=%.2e rad, F=%.2e N)\n', ...
        ab, max_obs_err, max_d_f64, max_f_f64, max_d_f32, max_f_f32);
    verifyLessThan(testCase, max_obs_err, 1e-12);
    verifyLessThan(testCase, max_u_err_json, tol);
    verifyLessThan(testCase, max_u_err_json, 1e-10);
    if has_mat
        verifyLessThan(testCase, max_u_err_mat, 1e-10);
    end
end
end

% -------------------------------------------------------------------------
% 2. History Ring Buffer & Physical Actuator Bounds
% -------------------------------------------------------------------------
function testHistoryRingBufferAndActuatorBounds(testCase)
p = testCase.TestData.params;
eq_d = testCase.TestData.eq_spec.nominal.drift;
Ts = double(testCase.TestData.protocol.simulation.Ts_ctrl);
x5_star = double(eq_d.x5_star(:));
u_star  = double(eq_d.u_star(:));

[ctrl_fn, cs0, cfg] = rl_policy_controller('RL-DR-Hist');
verifyEqual(testCase, cfg.K_hist, 6);
verifyEqual(testCase, cfg.obs_dim, 54);

% Step 1: all 6 slots initialized identically to o_0
[~, cs, ~] = ctrl_fn(x5_star + [0.5; -0.2; 0.1; 0.4; 0.05], u_star, 0.0, cs0);
verifyTrue(testCase, cs.initialized);
o0 = cs.obs_buf(1:9);
for slot = 2:6
    chunk = cs.obs_buf((slot - 1) * 9 + 1 : slot * 9);
    verifyLessThan(testCase, max(abs(chunk - o0)), 1e-14);
end

% Steps 2..7: verify exact LIFO shifting [o_t; o_{t-1}; ...; o_{t-5}]
frames = zeros(9, 7);
frames(:, 1) = o0;
for k = 2:7
    xk = x5_star + [0.1 * k; -0.05 * k; 0.03 * k; 0.2 * k; 0.01 * k];
    uk = u_star + [0.005 * k; 50.0 * k];
    [~, cs, ~] = ctrl_fn(xk, uk, (k - 1) * Ts, cs);
    frames(:, k) = cs.obs_buf(1:9);
    for slot = 1:6
        src_idx = max(1, k - (slot - 1));
        chunk = cs.obs_buf((slot - 1) * 9 + 1 : slot * 9);
        verifyLessThan(testCase, max(abs(chunk - frames(:, src_idx))), 1e-14);
    end
end

% Actuator bounds across 100 extreme states & boundary u_prev values
rng(7);
max_dd = p.delta_rate_max * Ts;
max_df = p.Fx_r_rate_max * Ts;
u_prev_cases = [ ...
    p.delta_min, p.Fx_r_min; ...
    p.delta_max, p.Fx_r_max_nominal; ...
    p.delta_min, p.Fx_r_max_nominal; ...
    p.delta_max, p.Fx_r_min];
for k = 1:100
    xk = x5_star + [4.0 * (2 * rand - 1); 4.0 * (2 * rand - 1); ...
        1.4 * (2 * rand - 1); 5.0 * (2 * rand - 1); 1.0 * (2 * rand - 1)];
    if k <= 4
        up = u_prev_cases(k, :).';
    else
        up = [p.delta_min + (p.delta_max - p.delta_min) * rand; ...
              p.Fx_r_min + (p.Fx_r_max_nominal - p.Fx_r_min) * rand];
    end
    [u_cmd, cs, ~] = ctrl_fn(xk, up, k * Ts, cs);
    verifyTrue(testCase, all(isfinite(u_cmd)));
    verifyGreaterThanOrEqual(testCase, u_cmd(1), p.delta_min - 1e-12);
    verifyLessThanOrEqual(testCase, u_cmd(1), p.delta_max + 1e-12);
    verifyGreaterThanOrEqual(testCase, u_cmd(2), p.Fx_r_min - 1e-9);
    verifyLessThanOrEqual(testCase, u_cmd(2), p.Fx_r_max_nominal + 1e-9);
    verifyLessThanOrEqual(testCase, abs(u_cmd(1) - up(1)), max_dd + 1e-12);
    verifyLessThanOrEqual(testCase, abs(u_cmd(2) - up(2)), max_df + 1e-9);
end
end

% -------------------------------------------------------------------------
% 3. Base-MATLAB Inference Latency (< 0.5 ms mean & P95)
% -------------------------------------------------------------------------
function testInferenceLatencyUnderHalfMs(testCase)
ablations = testCase.TestData.ablations;
target_ms = double(testCase.TestData.protocol.experiments.exp07_rl_comparison.inference_time_target_ms);
eq_d = testCase.TestData.eq_spec.nominal.drift;
x5_star = double(eq_d.x5_star(:));
u_star  = double(eq_d.u_star(:));

for a_idx = 1:numel(ablations)
    ab = ablations{a_idx};
    [ctrl_fn, cs0, ~] = rl_policy_controller(ab);
    cs = cs0;
    % Warmup 50 calls
    for w = 1:50
        [~, cs, ~] = ctrl_fn(x5_star + [0.1; -0.1; 0.02; 0.1; 0.01], u_star, 0.0, cs);
    end

    n_bench = 1000;
    t_ms = zeros(n_bench, 1);
    u_p = u_star;
    for k = 1:n_bench
        t0 = tic;
        [u_p, cs, ~] = ctrl_fn(x5_star + [0.05; -0.05; 0.01; 0.05; 0.005], u_p, k * 0.02, cs);
        t_ms(k) = toc(t0) * 1e3;
    end
    mean_ms = mean(t_ms);
    s = sort(t_ms);
    p95_ms = s(round(0.95 * n_bench));
    fprintf('  [Timing] %-10s | mean=%.4f ms | median=%.4f ms | P95=%.4f ms | max=%.4f ms (target < %.2f ms)\n', ...
        ab, mean_ms, median(t_ms), p95_ms, max(t_ms), target_ms);
    verifyLessThan(testCase, mean_ms, target_ms);
    verifyLessThan(testCase, p95_ms, target_ms);
end
end

% -------------------------------------------------------------------------
% 4. Exp 4A Steady Tracking & Exp 4B Radial Recovery (RL-DR-Hist)
% -------------------------------------------------------------------------
function testRLDRHistExp4AAndExp4BPerformance(testCase)
p = testCase.TestData.params;
proto = testCase.TestData.protocol;
eq_d = testCase.TestData.eq_spec.nominal.drift;
V_star = double(eq_d.V_m_s);
R_star = double(eq_d.R_m);
beta_star = double(eq_d.beta_rad);
r_star = double(eq_d.r_star);
u_star = double(eq_d.u_star(:));

[ctrl_fn, cs0, ~] = rl_policy_controller('RL-DR-Hist');

% Exp 4A representative case (+3 deg, +0.5 m)
b0 = beta_star + deg2rad(3.0);
x0_4a = [V_star * cos(b0); V_star * sin(b0); r_star; 0.5; 0.0];
sim_4a = run_closed_loop_sim(x0_4a, ctrl_fn, cs0, p, ...
    struct('T_sim', 20.0, 'R_star', R_star, 'u_init', u_star));
m_4a = evaluate_run(sim_4a, eq_d, p, proto);

verifyTrue(testCase, m_4a.recovery_and_survival.survived);
verifyTrue(testCase, m_4a.recovery_and_survival.recovered);
verifyLessThan(testCase, m_4a.attitude_and_speed_tracking.beta_rmse_deg, 0.5);
verifyLessThan(testCase, m_4a.path_tracking.e_r_rmse_m, double(proto.recovery_band.e_r_m));
verifyEqual(testCase, m_4a.saturation_and_feasibility.solver_infeasible_steps, 0);

% Exp 4B both +3.0 m and -3.0 m radial offsets
for er0 = [3.0, -3.0]
    x0_4b = [V_star * cos(beta_star); V_star * sin(beta_star); r_star; er0; 0.0];
    sim_4b = run_closed_loop_sim(x0_4b, ctrl_fn, cs0, p, ...
        struct('T_sim', 20.0, 'R_star', R_star, 'u_init', u_star));
    m_4b = evaluate_run(sim_4b, eq_d, p, proto);
    verifyTrue(testCase, m_4b.recovery_and_survival.survived);
    verifyTrue(testCase, m_4b.recovery_and_survival.recovered);
    verifyLessThan(testCase, m_4b.path_tracking.e_r_rmse_m, 0.5);
    verifyEqual(testCase, m_4b.saturation_and_feasibility.solver_infeasible_steps, 0);
end
end

% -------------------------------------------------------------------------
% 5. Simulink drift_eval_harness.slx Closed-Loop Cross-Alignment (< 1e-6)
% -------------------------------------------------------------------------
function testSimulinkDriftEvalHarnessClosedLoopParity(testCase)
root = testCase.TestData.root;
p = testCase.TestData.params;
proto = testCase.TestData.protocol;
eq_d = testCase.TestData.eq_spec.nominal.drift;
tol = double(proto.experiments.exp03_equilibrium.simulink_parity_tol); % 1e-6

dt_sim  = double(proto.simulation.dt_sim);
Ts_ctrl = double(proto.simulation.Ts_ctrl);
R_star  = double(eq_d.R_m);
V_star  = double(eq_d.V_m_s);
beta_star = double(eq_d.beta_rad);
r_star  = double(eq_d.r_star);
u_star  = double(eq_d.u_star(:));

T_cl = 5.0;
b0 = beta_star + deg2rad(3.0);
x0_5d = [V_star * cos(b0); V_star * sin(b0); r_star; 0.5; 0.0];
pose0 = polar_error_kinematics('polar_to_global', x0_5d(4:5), x0_5d(1:3), R_star, 0.0);
x0_8d = [x0_5d(1:3); pose0; x0_5d(4:5)];

[ctrl_fn, cs0, cfg] = rl_policy_controller('RL-DR-Hist');

% 5a) Run closed-loop in MATLAB eval/run_closed_loop_sim.m with low-mu patch [2.0, 2.6] s
opts_ml = struct( ...
    'dt_sim', dt_sim, ...
    'Ts_ctrl', Ts_ctrl, ...
    'T_sim', T_cl, ...
    'R_star', R_star, ...
    'u_init', u_star, ...
    'mu_patch', struct('t_start_s', 2.0, 't_end_s', 2.6, 'mu_scale_drop', 0.70, 'mu_scale_nominal', 1.0), ...
    'enforce_termination', true, ...
    'apply_limits', true);
sim_ml = run_closed_loop_sim(x0_8d, ctrl_fn, cs0, p, opts_ml);
n_ctrl = sim_ml.n_ctrl_exec;

% 5b) Run unmodified simulink/drift_eval_harness.slx (ode4, 500 Hz, actuator limits ON)
slx_path = fullfile(root, 'simulink', 'drift_eval_harness.slx');
verifyEqual(testCase, exist(slx_path, 'file'), 4, 'Missing simulink/drift_eval_harness.slx');

N_sub = round(T_cl / dt_sim);
t_500 = (0:(N_sub - 1))' * dt_sim;
mu_vec = ones(N_sub, 1);
mu_vec(t_500 >= 2.0 - 1e-12 & t_500 < 2.6 - 1e-12) = 0.70;
p_vec = pack_p_vec(p, R_star);

u_ol_data = [sim_ml.t(1:n_ctrl), sim_ml.delta_cmd_rad(1:n_ctrl), sim_ml.Fx_r_cmd_N(1:n_ctrl)];

[~, mdl_name, ~] = fileparts(slx_path);
load_system(slx_path);
c_mdl = onCleanup(@() close_system(mdl_name, 0));

simIn = Simulink.SimulationInput(mdl_name);
vars = { ...
    'dt_sim', dt_sim; ...
    'Ts_ctrl', Ts_ctrl; ...
    'T_sim', T_cl; ...
    'p_vec', p_vec; ...
    'x0_8d', x0_8d; ...
    'u_init', u_star; ...
    'u_open_loop_data', u_ol_data; ...
    'mu_scale_data', [t_500, mu_vec]; ...
    'ctrl_mode', 0.0; ...
    'enable_actuator_limits', 1.0; ...
    'impulse_cfg', [0.0; 5.0; 0.0; 0.0]};
for i = 1:size(vars, 1)
    simIn = simIn.setVariable(vars{i, 1}, vars{i, 2}, 'Workspace', mdl_name);
end
simOut = sim(simIn);

x_sl_ts = get_yout_ts(simOut.yout, 'x_8d', 1);
u_sl_ts = get_yout_ts(simOut.yout, 'u_applied', 2);
t_sl = double(x_sl_ts.Time(:));
x_sl = squeeze_to_2d(double(x_sl_ts.Data), numel(t_sl), 8);
u_sl = squeeze_to_2d(double(u_sl_ts.Data), numel(double(u_sl_ts.Time(:))), 2);

x_sl_50 = sample_at_times(t_sl, x_sl, sim_ml.t);
u_sl_50 = sample_at_times(double(u_sl_ts.Time(:)), u_sl, sim_ml.t(1:n_ctrl));

state_diff = abs(x_sl_50 - sim_ml.x);
state_diff(:, 8) = abs(polar_error_kinematics('wrap_angle', x_sl_50(:, 8) - sim_ml.x(:, 8)));
max_state_err = max(state_diff, [], 'all');

u_ml_50 = [sim_ml.delta_applied_rad(1:n_ctrl), sim_ml.Fx_r_applied_N(1:n_ctrl)];
max_u_err = max(abs(u_sl_50 - u_ml_50), [], 'all');

% Closed-loop policy re-evaluation on Simulink's returned states & applied u_prev
cs_chk = cs0;
u_prev_chk = u_star;
max_policy_action_err = 0.0;
for k = 1:n_ctrl
    x5_sl_k = [x_sl_50(k, 1:3).'; x_sl_50(k, 7); polar_error_kinematics('wrap_angle', x_sl_50(k, 8))];
    [u_cmd_chk, cs_chk, ~] = ctrl_fn(x5_sl_k, u_prev_chk, sim_ml.t(k), cs_chk);
    err_k = max(abs(u_cmd_chk - [sim_ml.delta_cmd_rad(k); sim_ml.Fx_r_cmd_N(k)]));
    max_policy_action_err = max(max_policy_action_err, err_k);
    u_prev_chk = u_sl_50(k, :).';
end

fprintf('  [Simulink Parity] RL-DR-Hist (T=%.1fs + low-mu patch) | max_8D_state_err=%.3e | max_u_app_err=%.3e | closed_loop_action_err=%.3e (tol=%.1e)\n', ...
    T_cl, max_state_err, max_u_err, max_policy_action_err, tol);

verifyLessThan(testCase, max_state_err, tol);
verifyLessThan(testCase, max_u_err, 1e-9);
verifyLessThan(testCase, max_policy_action_err, tol);

% Persist Simulink parity report for run_exp07_rl.m summary
sim_rep = struct( ...
    'ablation_tag', cfg.ablation_tag, ...
    'T_s', T_cl, ...
    'scenario', 'Exp 4A (+3 deg, +0.5 m) + mid-run low-mu patch [2.0, 2.6] s (mu=0.70)', ...
    'max_8d_state_err', max_state_err, ...
    'max_u_applied_err', max_u_err, ...
    'closed_loop_action_err', max_policy_action_err, ...
    'tolerance', tol, ...
    'passed', logical(max_state_err < tol && max_u_err < 1e-9 && max_policy_action_err < tol));
rep_path = fullfile(root, 'results', 'exp07_rl', 'simulink_rl_parity.json');
fid = fopen(rep_path, 'w');
if fid > 0
    c_f = onCleanup(@() fclose(fid));
    fwrite(fid, jsonencode(sim_rep, 'PrettyPrint', true), 'char');
    clear c_f;
end
clear c_mdl;
end

% =========================================================================
% Local Helpers (matching simulink/verify_simulink_parity.m)
% =========================================================================
function p_vec = pack_p_vec(params, R_star)
p_vec = [ ...
    params.m; params.Iz; params.lf; params.lr; params.Fz_f; params.Fz_r; ...
    params.front.B; params.front.C; params.front.mu_nom; params.front.E; ...
    params.rear.B; params.rear.C; params.rear.mu_nom; params.rear.E; ...
    params.epsilon_F_ratio; params.alpha_official_max_rad; ...
    params.delta_min; params.delta_max; params.delta_rate_max; ...
    params.Fx_r_min; params.Fx_r_max_nominal; params.Fx_r_rate_max; R_star];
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
    min_d = min(d);
    idx = find(d <= min_d + 1e-12, 1, 'last');
    Y(i, :) = X_src(idx, :);
end
end

function ts = get_yout_ts(yout, sig_name, fallback_idx)
el = [];
try
    names = yout.getElementNames();
    if any(strcmp(names, sig_name))
        el = yout.getElement(sig_name);
    end
catch
    el = [];
end
if isempty(el)
    el = yout.getElement(fallback_idx);
end
ts = el.Values;
end
