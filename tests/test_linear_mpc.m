function tests = test_linear_mpc
%TEST_LINEAR_MPC Comprehensive Base-MATLAB verification suite for P3.2/P3.3b:
% pre-factored ADMM QP solver, unconstrained LQR-5D equivalence, active
% amplitude & rate constraint enforcement, fallback handling, toolbox stub,
% and Gate P3 Exp 4A / 4B closed-loop performance.
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
root = fileparts(fileparts(mfilename('fullpath')));
previous = path;
addpath(fullfile(root, 'config'), fullfile(root, 'models'), ...
    fullfile(root, 'controllers'), fullfile(root, 'eval'));
testCase.TestData.root = root;
testCase.TestData.cleanup = onCleanup(@() path(previous));
testCase.TestData.params = load_vehicle_params(fullfile(root, 'config', 'vehicle_params.json'));
testCase.TestData.protocol = jsondecode(fileread(fullfile(root, 'config', 'test_protocol.json')));
testCase.TestData.eq_spec = jsondecode(fileread(fullfile(root, 'config', 'equilibrium_spec.json')));
testCase.TestData.weights = jsondecode(fileread(fullfile(root, 'config', 'tier1_weights.json')));
end

% -------------------------------------------------------------------------
% 1. Base MATLAB QP Solver: KKT Optimality on Constrained Problems (< 1e-5)
% -------------------------------------------------------------------------
function testQPSolverKKTOptimality(testCase)
% 1a) Small analytic constrained QP with known exact solution
% min 0.5*(2*z1^2 + 10*z2^2) - 4*z1 - 20*z2  s.t.  z1 + z2 <= 2, z1 >= 0, z2 >= 0
% Unconstrained optimum is (2, 2); sum = 4 > 2 -> active sum constraint:
% 2*z1 - 4 + lam = 0, 10*z2 - 20 + lam = 0, z1 + z2 = 2
% => (4-lam)/2 + (20-lam)/10 = 2 => 20 - 5*lam + 20 - lam = 20 => lam = 20/6 = 10/3
% => z1* = 1/3, z2* = 5/3
H = diag([2.0, 10.0]);
f = [-4.0; -20.0];
A = [1.0, 0.0; 0.0, 1.0; 1.0, 1.0];
l = [0.0; 0.0; -inf];
u = [inf; inf; 2.0];

cache = prep_qp_base(H, A);
[z, info] = solve_qp_base(cache, f, l, u);

verifyEqual(testCase, info.status, 0);
verifyEqual(testCase, z, [1/3; 5/3], 'AbsTol', 1e-8);
verifyLessThan(testCase, info.primal_res, 1e-8);
verifyLessThan(testCase, info.dual_res, 1e-8);
verifyLessThanOrEqual(testCase, info.constraint_viol, 1e-9);

% 1b) Badly scaled 50-variable MPC-like QP (1e8 Hessian ratio!)
[~, ~, cfg] = linear_mpc();
rng(42);
dx_big = [-2.5; -3.0; 0.7; 2.8; -0.20];
f_mpc = cfg.F * dx_big;
u_prev = cfg.u_star;
du_prev = u_prev - cfg.u_star;
l_vec = cfg.l_base;
u_vec = cfg.u_base;
l_vec(1:2) = max(l_vec(1:2), du_prev - cfg.du_max_step);
u_vec(1:2) = min(u_vec(1:2), du_prev + cfg.du_max_step);

[z_mpc, info_mpc] = solve_qp_base(cfg.qp_cache, f_mpc, l_vec, u_vec, cfg.qp_opts);
verifyEqual(testCase, info_mpc.status, 0);
verifyLessThan(testCase, info_mpc.primal_res, 1e-5);
verifyLessThan(testCase, info_mpc.dual_res, 1e-5);
verifyLessThanOrEqual(testCase, info_mpc.constraint_viol, 1e-9);

% Independent KKT stationarity, complementarity, and dual sign check
Az = cfg.A_con * z_mpc;
y = info_mpc.y;
stat_err = max(abs(cfg.H * z_mpc + f_mpc + cfg.A_con.' * y));
verifyLessThan(testCase, stat_err, 1e-5);
% Complementarity: y_i > 0 => Az_i ~ u_i; y_i < 0 => Az_i ~ l_i
pos_y = y > 1e-6;
neg_y = y < -1e-6;
if any(pos_y)
    verifyLessThan(testCase, max(abs(Az(pos_y) - u_vec(pos_y))), 1e-5);
end
if any(neg_y)
    verifyLessThan(testCase, max(abs(Az(neg_y) - l_vec(neg_y))), 1e-5);
end
end

% -------------------------------------------------------------------------
% 2. Unconstrained LQR-5D Equivalence (< 1e-5)
% -------------------------------------------------------------------------
function testUnconstrainedLQR5DEquivalence(testCase)
eq_d = testCase.TestData.eq_spec.nominal.drift;
w = testCase.TestData.weights;
x5_star = double(eq_d.x5_star(:));
u_star  = double(eq_d.u_star(:));
K5 = double(w.K_5);

[mpc_fn, mpc_cs, ~] = linear_mpc();

% Test several small perturbations strictly inside amplitude & rate limits
dxs = [ ...
     0.02, -0.02,  0.005,  0.03,  0.002; ...
    -0.03,  0.02, -0.004, -0.04, -0.003; ...
     0.01,  0.01,  0.002,  0.02, -0.001; ...
    -0.01, -0.01, -0.002, -0.02,  0.002]';

max_diff = 0.0;
for k = 1:size(dxs, 2)
    dx = dxs(:, k);
    [u_mpc, mpc_cs, info] = mpc_fn(x5_star + dx, u_star, 0.0, mpc_cs);
    u_lqr = u_star - K5 * dx;
    diff_k = max(abs(u_mpc - u_lqr));
    max_diff = max(max_diff, diff_k);
    verifyEqual(testCase, info.status, 0);
    verifyFalse(testCase, info.fallback_used);
end
verifyLessThan(testCase, max_diff, 1e-5);
end

% -------------------------------------------------------------------------
% 3. Active Amplitude & Rate Constraint Enforcement (<= 1e-9 violation)
% -------------------------------------------------------------------------
function testActiveAmplitudeAndRateConstraints(testCase)
p = testCase.TestData.params;
eq_d = testCase.TestData.eq_spec.nominal.drift;
x5_star = double(eq_d.x5_star(:));
u_star  = double(eq_d.u_star(:));
Ts = double(eq_d.Ts_s);

[mpc_fn, mpc_cs, cfg] = linear_mpc();

% 3a) Severe perturbation forcing rate saturation from u_star
dx_rate = [-3.0; -4.0; 1.0; 3.5; -0.35];
[u_cmd, mpc_cs, info] = mpc_fn(x5_star + dx_rate, u_star, 0.0, mpc_cs);
verifyEqual(testCase, info.status, 0);
verifyLessThanOrEqual(testCase, abs(u_cmd(1) - u_star(1)), p.delta_rate_max * Ts + 1e-9);
verifyLessThanOrEqual(testCase, abs(u_cmd(2) - u_star(2)), p.Fx_r_rate_max * Ts + 1e-9);
verifyLessThanOrEqual(testCase, abs(u_cmd(1)), p.delta_max + 1e-9);
verifyGreaterThanOrEqual(testCase, u_cmd(2), p.Fx_r_min - 1e-9);
verifyLessThanOrEqual(testCase, u_cmd(2), p.Fx_r_max_nominal + 1e-9);
verifyLessThanOrEqual(testCase, info.qp_constraint_viol, 1e-9);

% 3b) Start near upper/lower amplitude bounds -> enforce amplitude caps strictly
u_near_max = [p.delta_max - deg2rad(0.2); p.Fx_r_max_nominal - 20.0];
[u_cmd2, ~, info2] = mpc_fn(x5_star + [4.0; 4.0; -1.2; -4.0; 0.4], u_near_max, 0.0, mpc_cs);
verifyEqual(testCase, info2.status, 0);
verifyLessThanOrEqual(testCase, abs(u_cmd2(1)), p.delta_max + 1e-9);
verifyGreaterThanOrEqual(testCase, u_cmd2(2), p.Fx_r_min - 1e-9);
verifyLessThanOrEqual(testCase, u_cmd2(2), p.Fx_r_max_nominal + 1e-9);
verifyLessThanOrEqual(testCase, abs(u_cmd2(1) - u_near_max(1)), p.delta_rate_max * Ts + 1e-9);
verifyLessThanOrEqual(testCase, abs(u_cmd2(2) - u_near_max(2)), p.Fx_r_rate_max * Ts + 1e-9);
verifyLessThanOrEqual(testCase, info2.qp_constraint_viol, 1e-9);

% Also verify full N_p predicted trajectory satisfies all constraints <= 1e-9
z_full = mpc_cs.z_prev;
Az_full = cfg.A_con * z_full;
l_chk = cfg.l_base; u_chk = cfg.u_base;
du_prev = u_star - cfg.u_star;
l_chk(1:2) = max(l_chk(1:2), du_prev - cfg.du_max_step);
u_chk(1:2) = min(u_chk(1:2), du_prev + cfg.du_max_step);
viol_full = max(0.0, max([l_chk - Az_full; Az_full - u_chk]));
verifyLessThanOrEqual(testCase, viol_full, 1e-9);
end

% -------------------------------------------------------------------------
% 4. Infeasibility / Max-Iter Fallback Injection Test
% -------------------------------------------------------------------------
function testInfeasibilityAndFallbackHandling(testCase)
p = testCase.TestData.params;
eq_d = testCase.TestData.eq_spec.nominal.drift;
x5_star = double(eq_d.x5_star(:));
u_star  = double(eq_d.u_star(:));

% 4a) Direct solve_qp_base infeasible bounds (l > u) -> status = -1
H = eye(2); f = [0; 0]; A = eye(2); l = [2; 0]; u = [1; 1];
[~, info_inf] = solve_qp_base(H, f, A, l, u);
verifyEqual(testCase, info_inf.status, -1);
verifyTrue(testCase, info_inf.fallback_used);

% 4b) Force non-convergence in linear_mpc via max_iter=1 + polish=false on constrained step
opts_fail = struct('qp_opts', struct('max_iter', 1, 'polish', false, 'eps_abs', 1e-12, 'eps_rel', 1e-12));
[mpc_fail, cs_fail, ~] = linear_mpc(opts_fail);
dx_hard = [-4.0; -5.0; 1.2; 4.0; -0.4];
[u_fb, ~, info_fb] = mpc_fail(x5_star + dx_hard, u_star, 0.0, cs_fail);

verifyTrue(testCase, all(isfinite(u_fb)));
verifyEqual(testCase, info_fb.status, -1);
verifyTrue(testCase, info_fb.fallback_used);
% Fallback output must still obey physical actuator limits
verifyLessThanOrEqual(testCase, abs(u_fb(1)), p.delta_max + 1e-12);
verifyGreaterThanOrEqual(testCase, u_fb(2), p.Fx_r_min - 1e-12);
verifyLessThanOrEqual(testCase, u_fb(2), p.Fx_r_max_nominal + 1e-9);
verifyLessThanOrEqual(testCase, abs(u_fb(1) - u_star(1)), p.delta_rate_max * 0.02 + 1e-12);
verifyLessThanOrEqual(testCase, abs(u_fb(2) - u_star(2)), p.Fx_r_rate_max * 0.02 + 1e-9);
end

% -------------------------------------------------------------------------
% 5. Reserved mathworks_toolbox Stub Throws drift:ToolboxUnavailable
% -------------------------------------------------------------------------
function testMathworksToolboxStubError(testCase)
eq_d = testCase.TestData.eq_spec.nominal.drift;
if exist('quadprog', 'file') ~= 2 && exist('quadprog', 'file') ~= 6
    % 5a) Direct solve_qp_base stub
    verifyError(testCase, ...
        @() solve_qp_base(eye(2), [0; 0], eye(2), [-1; -1], [1; 1], ...
            struct('solver_backend', 'mathworks_toolbox')), ...
        'drift:ToolboxUnavailable');

    % 5b) linear_mpc stub
    [mpc_tb, cs_tb, ~] = linear_mpc(struct('solver_backend', 'mathworks_toolbox'));
    verifyError(testCase, ...
        @() mpc_tb(double(eq_d.x5_star(:)), double(eq_d.u_star(:)), 0.0, cs_tb), ...
        'drift:ToolboxUnavailable');
else
    % When Optimization Toolbox IS installed, verify quadprog backend matches base_matlab
    [z_base, ~] = solve_qp_base(eye(2), [-0.5; 2.0], eye(2), [-1; -1], [1; 1], ...
        struct('solver_backend', 'base_matlab'));
    [z_tb, info_tb] = solve_qp_base(eye(2), [-0.5; 2.0], eye(2), [-1; -1], [1; 1], ...
        struct('solver_backend', 'mathworks_toolbox'));
    verifyEqual(testCase, info_tb.solver_backend, 'mathworks_toolbox');
    verifyLessThan(testCase, max(abs(z_base - z_tb)), 1e-6);

    [mpc_b, cs_b, ~] = linear_mpc(struct('solver_backend', 'base_matlab'));
    [mpc_tb, cs_tb, ~] = linear_mpc(struct('solver_backend', 'mathworks_toolbox'));
    x_test = double(eq_d.x5_star(:)) + [0.2; -0.3; 0.1; 1.0; -0.05];
    u_prev = double(eq_d.u_star(:));
    [u_b, ~, ~] = mpc_b(x_test, u_prev, 0.0, cs_b);
    [u_tb, ~, ~] = mpc_tb(x_test, u_prev, 0.0, cs_tb);
    verifyLessThan(testCase, abs(u_b(1) - u_tb(1)), 1e-5);
    verifyLessThan(testCase, abs(u_b(2) - u_tb(2)), 1.0);
end
end

% -------------------------------------------------------------------------
% 6. Gate P3 Closed-Loop Performance: Exp 4A & Exp 4B Thresholds
% -------------------------------------------------------------------------
function testGateP3Exp4AAndExp4BThresholds(testCase)
p = testCase.TestData.params;
proto = testCase.TestData.protocol;
eq_d = testCase.TestData.eq_spec.nominal.drift;
V_star = double(eq_d.V_m_s);
R_star = double(eq_d.R_m);
beta_star = double(eq_d.beta_rad);
r_star = double(eq_d.r_star);
u_star = double(eq_d.u_star(:));

[mpc_fn, mpc_cs, ~] = linear_mpc();

% Exp 4A representative case (+3 deg, +0.5 m): |e_beta| < 0.5 deg, |e_r| < 0.10 m
b0 = beta_star + deg2rad(3.0);
x0_4a = [V_star * cos(b0); V_star * sin(b0); r_star; 0.5; 0.0];
sim_4a = run_closed_loop_sim(x0_4a, mpc_fn, mpc_cs, p, ...
    struct('T_sim', 20.0, 'R_star', R_star, 'u_init', u_star));
m_4a = evaluate_run(sim_4a, eq_d, p, proto);

verifyTrue(testCase, m_4a.recovery_and_survival.survived);
verifyTrue(testCase, m_4a.recovery_and_survival.recovered);
verifyLessThan(testCase, m_4a.attitude_and_speed_tracking.beta_rmse_deg, 0.5);
verifyLessThan(testCase, m_4a.path_tracking.e_r_rmse_m, 0.10);
verifyEqual(testCase, m_4a.saturation_and_feasibility.solver_infeasible_steps, 0);

% Exp 4B both +3.0 m and -3.0 m radial offsets recover cleanly to R* = 25 m
for er0 = [3.0, -3.0]
    x0_4b = [V_star * cos(beta_star); V_star * sin(beta_star); r_star; er0; 0.0];
    sim_4b = run_closed_loop_sim(x0_4b, mpc_fn, mpc_cs, p, ...
        struct('T_sim', 20.0, 'R_star', R_star, 'u_init', u_star));
    m_4b = evaluate_run(sim_4b, eq_d, p, proto);
    verifyTrue(testCase, m_4b.recovery_and_survival.survived);
    verifyTrue(testCase, m_4b.recovery_and_survival.recovered);
    verifyLessThan(testCase, m_4b.path_tracking.e_r_rmse_m, 0.5);
    verifyEqual(testCase, m_4b.saturation_and_feasibility.solver_infeasible_steps, 0);
end
end
