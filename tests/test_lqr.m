function tests = test_lqr
%TEST_LQR Comprehensive verification suite for Base MATLAB DARE solver,
% LQR-3D & LQR-5D controllers, shared Tier 1 weights, Gate P3 Exp 4A/4B
% thresholds, LQR-3D circle-center drift demonstration, and Simulink parity.
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
root = fileparts(fileparts(mfilename('fullpath')));
previous = path;
addpath(fullfile(root, 'config'), fullfile(root, 'models'), ...
        fullfile(root, 'eval'), fullfile(root, 'controllers'), ...
        fullfile(root, 'simulink'));
testCase.TestData.cleanup = onCleanup(@() path(previous));
testCase.TestData.root = root;
testCase.TestData.params = load_vehicle_params();
testCase.TestData.proto = jsondecode(fileread(fullfile(root, 'config', 'test_protocol.json')));
testCase.TestData.spec = jsondecode(fileread(fullfile(root, 'config', 'equilibrium_spec.json')));
testCase.TestData.weights = jsondecode(fileread(fullfile(root, 'config', 'tier1_weights.json')));
end

function testDAREResidualAndClosedLoopStability(testCase)
sp = testCase.TestData.spec;
w  = testCase.TestData.weights;
eq = sp.nominal.drift;

verifyEqual(testCase, char(w.version), '1.0');
verifyEqual(testCase, w.Q_3, w.Q_5(1:3, 1:3), 'AbsTol', 1e-14);

[K3, P3, info3] = solve_dare_base(eq.Ad3, eq.Bd3, w.Q_3, w.R);
[K5, P5, info5] = solve_dare_base(eq.Ad5, eq.Bd5, w.Q_5, w.R);

verifyTrue(testCase, info3.converged);
verifyTrue(testCase, info5.converged);
verifyLessThan(testCase, info3.riccati_residual_rel, 1e-12);
verifyLessThan(testCase, info5.riccati_residual_rel, 1e-12);
verifyLessThan(testCase, info3.max_abs_cl_eig, 1.0);
verifyLessThan(testCase, info5.max_abs_cl_eig, 1.0);

% Symmetry and positive-definiteness of P3 and P5
verifyEqual(testCase, P3, P3.', 'AbsTol', 1e-12);
verifyEqual(testCase, P5, P5.', 'AbsTol', 1e-12);
verifyGreaterThan(testCase, min(eig(P3)), 0.0);
verifyGreaterThan(testCase, min(eig(P5)), 0.0);

% Exact match with frozen config/tier1_weights.json
verifyEqual(testCase, K3, w.K_3, 'AbsTol', 1e-10);
verifyEqual(testCase, K5, w.K_5, 'AbsTol', 1e-10);
verifyEqual(testCase, P5, w.P_5, 'RelTol', 1e-10);
end

function testToolboxStubBehavior(testCase)
sp = testCase.TestData.spec;
w  = testCase.TestData.weights;
eq = sp.nominal.drift;
if exist('dlqr', 'file') ~= 2
    verifyError(testCase, @() solve_dare_base(eq.Ad5, eq.Bd5, w.Q_5, w.R, ...
        struct('solver_backend', 'mathworks_toolbox')), 'drift:ToolboxUnavailable');
    verifyError(testCase, @() lqr_controller('5d', ...
        struct('solver_backend', 'mathworks_toolbox')), 'drift:ToolboxUnavailable');
end
end

function testGateP3Exp4ASteadyTracking(testCase)
p = testCase.TestData.params;
proto = testCase.TestData.proto;
sp = testCase.TestData.spec;
eq = sp.nominal.drift;
[fn5, st5] = lqr_controller('5d');

c4a = proto.experiments.exp04a_steady_tracking.cases;
for k = 1:numel(c4a)
    b0 = eq.beta_rad + deg2rad(double(c4a(k).d_beta0_deg));
    x0 = [eq.V_m_s * cos(b0); eq.V_m_s * sin(b0); eq.r_star; double(c4a(k).d_er0_m); 0.0];
    sim = run_closed_loop_sim(x0, fn5, st5, p, struct('T_sim', 20.0, 'u_init', eq.u_star(:)));
    m = evaluate_run(sim, sp, p, proto);
    verifyTrue(testCase, m.recovery_and_survival.survived);
    verifyTrue(testCase, m.recovery_and_survival.recovered);
    % Gate P3 steady-state thresholds: |e_beta| < 0.5 deg, |e_r| < 0.10 m
    verifyLessThan(testCase, m.attitude_and_speed_tracking.beta_rmse_deg, 0.5);
    verifyLessThan(testCase, m.path_tracking.e_r_rmse_m, 0.10);
end
end

function testGateP3Exp4BRadialRecoveryAndLQR3DDrift(testCase)
p = testCase.TestData.params;
proto = testCase.TestData.proto;
sp = testCase.TestData.spec;
eq = sp.nominal.drift;

[fn3, st3] = lqr_controller('3d');
[fn5, st5] = lqr_controller('5d');

for er0 = [3.0, -3.0]
    x0 = [eq.x5_star(1:3); er0; 0.0];

    % LQR-5D must smoothly return to R* = 25 m and settle
    sim5 = run_closed_loop_sim(x0, fn5, st5, p, struct('T_sim', 20.0, 'u_init', eq.u_star(:)));
    m5 = evaluate_run(sim5, sp, p, proto);
    verifyTrue(testCase, m5.recovery_and_survival.survived);
    verifyTrue(testCase, m5.recovery_and_survival.recovered);
    verifyLessThan(testCase, abs(sim5.e_r(end)), 0.10);
    verifyLessThan(testCase, abs(rad2deg(sim5.beta(end) - eq.beta_rad)), 0.5);

    % LQR-3D diagnostic (enforce_er_termination=false): stabilizes attitude but
    % exhibits permanent circle-center drift (does NOT converge back to e_r = 0)
    sim3 = run_closed_loop_sim(x0, fn3, st3, p, struct('T_sim', 20.0, ...
        'u_init', eq.u_star(:), 'enforce_er_termination', false));
    m3 = evaluate_run(sim3, sp, p, proto);
    verifyFalse(testCase, sim3.terminated_early);
    verifyLessThan(testCase, m3.attitude_and_speed_tracking.beta_rmse_deg, 0.5);
    verifyFalse(testCase, m3.recovery_and_survival.recovered);
    verifyGreaterThan(testCase, max(abs(sim3.e_r(end-200:end))), 1.0);
end
end

function testSimulinkClosedLoopParityLQR5D(testCase)
root = testCase.TestData.root;
p = testCase.TestData.params;
proto = testCase.TestData.proto;
sp = testCase.TestData.spec;
eq = sp.nominal.drift;

slx_path = fullfile(root, 'simulink', 'drift_eval_harness.slx');
verifyEqual(testCase, exist(slx_path, 'file'), 4);

dt_sim = double(proto.simulation.dt_sim);
Ts_ctrl = double(proto.simulation.Ts_ctrl);
R_star = double(eq.R_m);
T_cl = 5.0;

[fn5, st5, cfg5] = lqr_controller('5d');
x0_5d = [cfg5.x5_star(1:3); 3.0; 0.0];
pose0 = polar_error_kinematics('polar_to_global', x0_5d(4:5), x0_5d(1:3), R_star, 0.0);
x0_8d = [x0_5d(1:3); pose0; x0_5d(4:5)];

sim_ml = run_closed_loop_sim(x0_8d, fn5, st5, p, struct( ...
    'dt_sim', dt_sim, 'Ts_ctrl', Ts_ctrl, 'T_sim', T_cl, 'R_star', R_star, ...
    'u_init', cfg5.u_star, 'enforce_termination', false, 'apply_limits', true));

p_vec = [ ...
    p.m; p.Iz; p.lf; p.lr; p.Fz_f; p.Fz_r; ...
    p.front.B; p.front.C; p.front.mu_nom; p.front.E; ...
    p.rear.B; p.rear.C; p.rear.mu_nom; p.rear.E; ...
    p.epsilon_F_ratio; p.alpha_official_max_rad; ...
    p.delta_min; p.delta_max; p.delta_rate_max; ...
    p.Fx_r_min; p.Fx_r_max_nominal; p.Fx_r_rate_max; R_star];

[~, mdl_name, ~] = fileparts(slx_path);
load_system(slx_path);
c_mdl = onCleanup(@() close_system(mdl_name, 0));

simIn = Simulink.SimulationInput(mdl_name);
pairs = { ...
    'dt_sim', dt_sim; 'Ts_ctrl', Ts_ctrl; 'T_sim', T_cl; ...
    'p_vec', p_vec; 'x0_8d', x0_8d; 'u_init', cfg5.u_star; ...
    'u_open_loop_data', [0.0, 0.0, 0.0; T_cl, 0.0, 0.0]; ...
    'mu_scale_data', [0.0, 1.0; T_cl, 1.0]; ...
    'ctrl_mode', 1.0; 'enable_actuator_limits', 1.0; ...
    'x5_star', cfg5.x5_star; 'u_star', cfg5.u_star; 'K_lqr', cfg5.K; ...
    'impulse_cfg', [0.0; 5.0; 0.0; 0.0]};
for i = 1:size(pairs, 1)
    simIn = simIn.setVariable(pairs{i, 1}, pairs{i, 2}, 'Workspace', mdl_name);
end
simOut = sim(simIn);
x_ts = simOut.yout.getElement('x_8d').Values;
t_sl = double(x_ts.Time(:));
raw  = double(x_ts.Data);
if ndims(raw) == 3
    x_sl = reshape(raw, 8, numel(t_sl)).';
elseif size(raw, 1) == numel(t_sl)
    x_sl = raw;
else
    x_sl = raw.';
end

x_sl_50 = zeros(numel(sim_ml.t), 8);
for i = 1:numel(sim_ml.t)
    d = abs(t_sl - sim_ml.t(i));
    idx = find(d <= min(d) + 1e-12, 1, 'last');
    x_sl_50(i, :) = x_sl(idx, :);
end
diff_8d = abs(x_sl_50 - sim_ml.x);
diff_8d(:, 8) = abs(polar_error_kinematics('wrap_angle', x_sl_50(:, 8) - sim_ml.x(:, 8)));
verifyLessThan(testCase, max(diff_8d, [], 'all'), 1e-6);
clear c_mdl;
end
