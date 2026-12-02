function tests = test_nmpc
%TEST_NMPC Comprehensive Base-MATLAB verification suite for Tier 2 NMPC (P4):
% offline symbolic code generation accuracy (< 1e-6 vs 10-substep RK4 & central
% FD at equilibrium and |beta| > 25 deg), zero online symbolic calls, small-
% perturbation LQR-5D / Linear MPC consistency, active amplitude & rate
% constraints (<= 1e-9), fallback injection, mathworks_toolbox stub, and
% Gate P4 Exp 4A / Exp 4B closed-loop performance.
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
root = fileparts(fileparts(mfilename('fullpath')));
previous = path;
addpath(fullfile(root, 'config'), fullfile(root, 'models'), ...
    fullfile(root, 'controllers'), fullfile(root, 'controllers', 'generated'), ...
    fullfile(root, 'eval'));
testCase.TestData.root = root;
testCase.TestData.cleanup = onCleanup(@() path(previous));
testCase.TestData.params = load_vehicle_params(fullfile(root, 'config', 'vehicle_params.json'));
testCase.TestData.protocol = jsondecode(fileread(fullfile(root, 'config', 'test_protocol.json')));
testCase.TestData.eq_spec = jsondecode(fileread(fullfile(root, 'config', 'equilibrium_spec.json')));
testCase.TestData.weights = jsondecode(fileread(fullfile(root, 'config', 'tier1_weights.json')));
end

% -------------------------------------------------------------------------
% 1. Generated Dynamics (< 1e-6 vs 10-substep RK4) & Analytical Jacobians
%    (< 1e-6 vs central FD) at Equilibrium and Large-Slip (|beta| > 25 deg)
% -------------------------------------------------------------------------
function testGeneratedDynamicsAndJacobians(testCase)
root = testCase.TestData.root;
p = testCase.TestData.params;
eq_d = testCase.TestData.eq_spec.nominal.drift;
Ts = double(eq_d.Ts_s);
R_star = double(eq_d.R_m);

% 1a) Confirm zero symbolic calls in all generated files
gen_dir = fullfile(root, 'controllers', 'generated');
gen_files = {'nmpc_ct_dyn_gen.m', 'nmpc_ct_dyn_jac_gen.m', ...
             'nmpc_disc_step.m', 'nmpc_disc_step_jac.m'};
for i = 1:numel(gen_files)
    fpath = fullfile(gen_dir, gen_files{i});
    verifyEqual(testCase, exist(fpath, 'file'), 2);
    txt = fileread(fpath);
    verifyEmpty(testCase, regexp(txt, '\<(syms|sym|subs)\>', 'once'), ...
        sprintf('Generated file %s must not contain symbolic calls.', gen_files{i}));
end

% Reference 10-substep RK4 plant integrator matching eval/run_closed_loop_sim.m
rhs5 = @(x, u) eval_rhs5_ref(x, u, p, R_star);

% Test points: equilibrium + two large-slip off-equilibrium states (|beta| > 25 deg)
x_eq   = double(eq_d.x5_star(:));
u_eq   = double(eq_d.u_star(:));
x_off1 = [12.0; -7.0;  1.3;  2.5; -0.35];   % beta = -30.26 deg
u_off1 = [deg2rad(-25.0); 6500.0];
x_off2 = [10.0; -8.0;  1.8; -3.0;  0.40];   % beta = -38.66 deg
u_off2 = [deg2rad(-35.0); 8500.0];
x_off3 = [12.5;  6.5; -0.4;  1.5;  0.20];   % beta = +27.47 deg (opposite slip)
u_off3 = [deg2rad(20.0);  0.0];

X_pts = [x_eq, x_off1, x_off2, x_off3];
U_pts = [u_eq, u_off1, u_off2, u_off3];

for k = 1:size(X_pts, 2)
    xt = X_pts(:, k);
    ut = U_pts(:, k);
    if k >= 2
        verifyGreaterThan(testCase, abs(rad2deg(atan2(xt(2), xt(1)))), 25.0);
    end

    % 10-substep RK4 reference
    x10 = xt;
    for s = 1:10
        x10 = rk4_step(@(z) rhs5(z, ut), x10, Ts / 10.0);
    end

    % Generated discrete step & analytical Jacobians
    xn_only = nmpc_disc_step(xt, ut, Ts, R_star);
    [xn, Ad, Bd] = nmpc_disc_step_jac(xt, ut, Ts, R_star);

    verifyLessThan(testCase, max(abs(xn - xn_only)), 1e-14);
    verifyLessThan(testCase, max(abs(xn - x10)), 1e-6);

    % Central finite differences of f_disc
    h_x = 1e-6;
    A_fd = zeros(5, 5);
    for j = 1:5
        dx = zeros(5, 1); dx(j) = h_x;
        A_fd(:, j) = (nmpc_disc_step(xt + dx, ut, Ts, R_star) - ...
                      nmpc_disc_step(xt - dx, ut, Ts, R_star)) / (2.0 * h_x);
    end
    h_u = [1e-6; 1e-2];
    B_fd = zeros(5, 2);
    for j = 1:2
        du = zeros(2, 1); du(j) = h_u(j);
        B_fd(:, j) = (nmpc_disc_step(xt, ut + du, Ts, R_star) - ...
                      nmpc_disc_step(xt, ut - du, Ts, R_star)) / (2.0 * h_u(j));
    end

    verifyLessThan(testCase, max(abs(Ad(:) - A_fd(:))), 1e-6);
    verifyLessThan(testCase, max(abs(Bd(:) - B_fd(:))), 1e-6);
end

% Verify equilibrium Jacobians match frozen Ad5, Bd5 in equilibrium_spec.json
[~, Ad_eq, Bd_eq] = nmpc_disc_step_jac(x_eq, u_eq, Ts, R_star);
verifyLessThan(testCase, max(abs(Ad_eq(:) - double(eq_d.Ad5(:)))), 1e-5);
verifyLessThan(testCase, max(abs(Bd_eq(:) - double(eq_d.Bd5(:)))), 1e-5);
end

% -------------------------------------------------------------------------
% 2. Small-Perturbation Unconstrained Convergence & LQR-5D / LMPC Parity
% -------------------------------------------------------------------------
function testSmallPerturbationConsistencyWithLQRAndLMPC(testCase)
eq_d = testCase.TestData.eq_spec.nominal.drift;
w = testCase.TestData.weights;
x5_star = double(eq_d.x5_star(:));
u_star  = double(eq_d.u_star(:));
K5 = double(w.K_5);

[nmpc_fn, nmpc_cs0, ~] = nmpc_controller();
[lmpc_fn, lmpc_cs0, ~] = linear_mpc();

% Small perturbations strictly inside amplitude & rate limits (independent points)
dxs = [ ...
     0.005, -0.005,  0.001,  0.01,  0.001; ...
    -0.005,  0.004, -0.001, -0.01, -0.001; ...
     0.002,  0.002,  0.0005, 0.005, -0.0005]';

for k = 1:size(dxs, 2)
    dx = dxs(:, k);
    [u_nmpc, ~, info_n] = nmpc_fn(x5_star + dx, u_star, 0.0, nmpc_cs0);
    [u_lmpc, ~, ~]      = lmpc_fn(x5_star + dx, u_star, 0.0, lmpc_cs0);
    u_lqr = u_star - K5 * dx;

    verifyEqual(testCase, info_n.status, 0);
    verifyFalse(testCase, info_n.fallback_used);
    verifyGreaterThanOrEqual(testCase, info_n.sqp_iters, 1);

    % Agreement with LQR-5D and Linear MPC on small perturbation
    verifyLessThan(testCase, abs(u_nmpc(1) - u_lqr(1)), 5e-4);
    verifyLessThan(testCase, abs(u_nmpc(2) - u_lqr(2)), 2.0);
    verifyLessThan(testCase, abs(u_nmpc(1) - u_lmpc(1)), 5e-4);
    verifyLessThan(testCase, abs(u_nmpc(2) - u_lmpc(2)), 2.0);
end

% Exact fixed point at equilibrium (fresh warm-start at equilibrium)
[u_eq_cmd, nmpc_cs_eq, info_eq] = nmpc_fn(x5_star, u_star, 0.0, nmpc_cs0);
verifyEqual(testCase, info_eq.status, 0);
verifyLessThan(testCase, abs(u_eq_cmd(1) - u_star(1)), 1e-8);
verifyLessThan(testCase, abs(u_eq_cmd(2) - u_star(2)), 1e-4);

% Second consecutive equilibrium call uses 1-iter RTI fast path and stays exact
[u_eq_cmd2, ~, info_eq2] = nmpc_fn(x5_star, u_star, 0.02, nmpc_cs_eq);
verifyEqual(testCase, info_eq2.status, 0);
verifyEqual(testCase, info_eq2.sqp_iters, 1);
verifyLessThan(testCase, abs(u_eq_cmd2(1) - u_star(1)), 1e-8);
verifyLessThan(testCase, abs(u_eq_cmd2(2) - u_star(2)), 1e-4);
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

[nmpc_fn, nmpc_cs, cfg] = nmpc_controller();

% 3a) Severe perturbation forcing rate saturation from u_star
dx_rate = [-3.0; -4.0; 1.0; 3.5; -0.35];
[u_cmd, nmpc_cs, info] = nmpc_fn(x5_star + dx_rate, u_star, 0.0, nmpc_cs);
verifyGreaterThanOrEqual(testCase, info.status, 0);
verifyFalse(testCase, info.fallback_used);
verifyLessThanOrEqual(testCase, abs(u_cmd(1) - u_star(1)), p.delta_rate_max * Ts + 1e-9);
verifyLessThanOrEqual(testCase, abs(u_cmd(2) - u_star(2)), p.Fx_r_rate_max * Ts + 1e-9);
verifyLessThanOrEqual(testCase, abs(u_cmd(1)), p.delta_max + 1e-9);
verifyGreaterThanOrEqual(testCase, u_cmd(2), p.Fx_r_min - 1e-9);
verifyLessThanOrEqual(testCase, u_cmd(2), p.Fx_r_max_nominal + 1e-9);
verifyLessThanOrEqual(testCase, info.qp_constraint_viol, 1e-9);

% Verify entire N_p horizon U_prev satisfies amplitude & rate limits <= 1e-9
U_plan = nmpc_cs.U_prev;
verifyLessThanOrEqual(testCase, max(abs(U_plan(1, :))), p.delta_max + 1e-9);
verifyGreaterThanOrEqual(testCase, min(U_plan(2, :)), p.Fx_r_min - 1e-9);
verifyLessThanOrEqual(testCase, max(U_plan(2, :)), p.Fx_r_max_nominal + 1e-9);
dU_plan = diff([u_star, U_plan], 1, 2);
verifyLessThanOrEqual(testCase, max(abs(dU_plan(1, :))), p.delta_rate_max * Ts + 1e-9);
verifyLessThanOrEqual(testCase, max(abs(dU_plan(2, :))), p.Fx_r_rate_max * Ts + 1e-9);

% 3b) Start near upper amplitude bounds -> enforce amplitude caps strictly
u_near_max = [p.delta_max - deg2rad(0.2); p.Fx_r_max_nominal - 20.0];
[u_cmd2, nmpc_cs2, info2] = nmpc_fn(x5_star + [4.0; 4.0; -1.2; -4.0; 0.4], u_near_max, 0.0, nmpc_cs);
verifyGreaterThanOrEqual(testCase, info2.status, 0);
verifyFalse(testCase, info2.fallback_used);
verifyLessThanOrEqual(testCase, abs(u_cmd2(1)), p.delta_max + 1e-9);
verifyGreaterThanOrEqual(testCase, u_cmd2(2), p.Fx_r_min - 1e-9);
verifyLessThanOrEqual(testCase, u_cmd2(2), p.Fx_r_max_nominal + 1e-9);
verifyLessThanOrEqual(testCase, abs(u_cmd2(1) - u_near_max(1)), p.delta_rate_max * Ts + 1e-9);
verifyLessThanOrEqual(testCase, abs(u_cmd2(2) - u_near_max(2)), p.Fx_r_rate_max * Ts + 1e-9);
verifyLessThanOrEqual(testCase, info2.qp_constraint_viol, 1e-9);
verifyEqual(testCase, size(nmpc_cs2.U_prev, 2), cfg.N_p);
end

% -------------------------------------------------------------------------
% 4. Fallback Injection Test (Finite Safe Output + fallback_used = true)
% -------------------------------------------------------------------------
function testFallbackInjectionHandling(testCase)
p = testCase.TestData.params;
eq_d = testCase.TestData.eq_spec.nominal.drift;
x5_star = double(eq_d.x5_star(:));
u_star  = double(eq_d.u_star(:));
Ts = double(eq_d.Ts_s);

% 4a) Explicit fallback hook
[fn_hook, cs_hook, ~] = nmpc_controller(struct('force_fallback', true));
[u_fb1, ~, info_fb1] = fn_hook(x5_star + [-2.0; -2.0; 0.6; 2.0; -0.2], u_star, 0.0, cs_hook);
verifyTrue(testCase, all(isfinite(u_fb1)));
verifyEqual(testCase, info_fb1.status, -1);
verifyTrue(testCase, info_fb1.fallback_used);
verifyLessThanOrEqual(testCase, abs(u_fb1(1)), p.delta_max + 1e-12);
verifyGreaterThanOrEqual(testCase, u_fb1(2), p.Fx_r_min - 1e-12);
verifyLessThanOrEqual(testCase, u_fb1(2), p.Fx_r_max_nominal + 1e-9);
verifyLessThanOrEqual(testCase, abs(u_fb1(1) - u_star(1)), p.delta_rate_max * Ts + 1e-12);
verifyLessThanOrEqual(testCase, abs(u_fb1(2) - u_star(2)), p.Fx_r_rate_max * Ts + 1e-9);

% 4b) QP failure injection via max_iter = 1, polish = false on constrained step
opts_fail = struct('qp_opts', struct('max_iter', 1, 'polish', false, 'eps_abs', 1e-12, 'eps_rel', 1e-12));
[fn_fail, cs_fail, ~] = nmpc_controller(opts_fail);
[u_fb2, ~, info_fb2] = fn_fail(x5_star + [-4.0; -5.0; 1.2; 4.0; -0.4], u_star, 0.0, cs_fail);
verifyTrue(testCase, all(isfinite(u_fb2)));
verifyEqual(testCase, info_fb2.status, -1);
verifyTrue(testCase, info_fb2.fallback_used);
verifyLessThanOrEqual(testCase, abs(u_fb2(1)), p.delta_max + 1e-12);
verifyGreaterThanOrEqual(testCase, u_fb2(2), p.Fx_r_min - 1e-12);
verifyLessThanOrEqual(testCase, u_fb2(2), p.Fx_r_max_nominal + 1e-9);
verifyLessThanOrEqual(testCase, abs(u_fb2(1) - u_star(1)), p.delta_rate_max * Ts + 1e-12);
verifyLessThanOrEqual(testCase, abs(u_fb2(2) - u_star(2)), p.Fx_r_rate_max * Ts + 1e-9);
end

% -------------------------------------------------------------------------
% 5. Reserved mathworks_toolbox Stub Throws drift:ToolboxUnavailable
% -------------------------------------------------------------------------
function testMathworksToolboxStubError(testCase)
if exist('nlmpc', 'file') ~= 2 && exist('nlmpc', 'file') ~= 6
    threw_expected = false;
    err_msg = '';
    try
        nmpc_controller(struct('solver_backend', 'mathworks_toolbox'));
    catch ME
        threw_expected = strcmp(ME.identifier, 'drift:ToolboxUnavailable');
        err_msg = ME.message;
    end
    verifyTrue(testCase, threw_expected, ...
        'Expected nmpc_controller with mathworks_toolbox to throw drift:ToolboxUnavailable.');
    verifyTrue(testCase, contains(err_msg, 'Model Predictive Control Toolbox'), ...
        'Error message must mention Model Predictive Control Toolbox.');
else
    % When MPC Toolbox IS installed, verify nmpc_controller accepts the backend without error
    [fn_tb, st_tb, ~] = nmpc_controller(struct('solver_backend', 'mathworks_toolbox'));
    verifyTrue(testCase, isa(fn_tb, 'function_handle') && isstruct(st_tb));
end
end

% -------------------------------------------------------------------------
% 6. Gate P4 Closed-Loop Performance: Exp 4A (all 4) & Exp 4B (+/-3 m)
% -------------------------------------------------------------------------
function testGateP4Exp4AAndExp4BThresholds(testCase)
p = testCase.TestData.params;
proto = testCase.TestData.protocol;
eq_d = testCase.TestData.eq_spec.nominal.drift;
V_star = double(eq_d.V_m_s);
R_star = double(eq_d.R_m);
beta_star = double(eq_d.beta_rad);
r_star = double(eq_d.r_star);
u_star = double(eq_d.u_star(:));

[nmpc_fn, nmpc_cs, ~] = nmpc_controller();

% Exp 4A (all 4 cases): |e_beta| < 0.5 deg, |e_r| < 0.10 m
cases_4a = proto.experiments.exp04a_steady_tracking.cases;
for i = 1:numel(cases_4a)
    c = cases_4a(i);
    b0 = beta_star + deg2rad(double(c.d_beta0_deg));
    x0 = [V_star * cos(b0); V_star * sin(b0); r_star + double(c.d_r0_rad_s); ...
          double(c.d_er0_m); deg2rad(double(c.d_echi0_deg))];
    sim = run_closed_loop_sim(x0, nmpc_fn, nmpc_cs, p, ...
        struct('T_sim', 20.0, 'R_star', R_star, 'u_init', u_star));
    m = evaluate_run(sim, eq_d, p, proto);

    verifyTrue(testCase, m.recovery_and_survival.survived);
    verifyTrue(testCase, m.recovery_and_survival.recovered);
    verifyLessThan(testCase, m.attitude_and_speed_tracking.beta_rmse_deg, 0.5);
    verifyLessThan(testCase, m.path_tracking.e_r_rmse_m, 0.10);
    verifyEqual(testCase, m.saturation_and_feasibility.solver_infeasible_steps, 0);
    verifyEqual(testCase, m.saturation_and_feasibility.solver_fallback_steps, 0);
end

% Exp 4B (both +3.0 m and -3.0 m): |e_beta| < 0.5 deg, |e_r| < 0.10 m in SS
cases_4b = proto.experiments.exp04b_radial_recovery.cases;
for i = 1:numel(cases_4b)
    c = cases_4b(i);
    x0 = [V_star * cos(beta_star); V_star * sin(beta_star); r_star; double(c.e_r0_m); 0.0];
    sim = run_closed_loop_sim(x0, nmpc_fn, nmpc_cs, p, ...
        struct('T_sim', 20.0, 'R_star', R_star, 'u_init', u_star));
    m = evaluate_run(sim, eq_d, p, proto);

    verifyTrue(testCase, m.recovery_and_survival.survived);
    verifyTrue(testCase, m.recovery_and_survival.recovered);
    verifyLessThan(testCase, m.attitude_and_speed_tracking.beta_rmse_deg, 0.5);
    verifyLessThan(testCase, m.path_tracking.e_r_rmse_m, 0.10);
    verifyEqual(testCase, m.saturation_and_feasibility.solver_infeasible_steps, 0);
    verifyEqual(testCase, m.saturation_and_feasibility.solver_fallback_steps, 0);
end
end

% -------------------------------------------------------------------------
% 7. Inner QP Backend Selection Preserved (#1 Regression Guard)
% -------------------------------------------------------------------------
function testInnerQPBackendSelectionPreserved(testCase)
eq_d = testCase.TestData.eq_spec.nominal.drift;
x5_star = double(eq_d.x5_star(:));
u_star  = double(eq_d.u_star(:));
x_probe = x5_star + [0.2; -0.3; 0.05; 0.5; 0.01];

[fn_b, st_b, cfg_b] = nmpc_controller(struct('solver_backend', 'base_matlab'));
verifyEqual(testCase, cfg_b.qp_solver_backend, 'base_matlab');
[~, ~, info_b] = fn_b(x_probe, u_star, 0.0, st_b);
verifyEqual(testCase, info_b.qp_solver_backend, 'base_matlab');

if exist('quadprog', 'file') == 2 || exist('quadprog', 'file') == 6
    [fn_q, st_q, cfg_q] = nmpc_controller(struct('solver_backend', 'base_matlab', ...
        'qp_opts', struct('solver_backend', 'mathworks_toolbox')));
    verifyEqual(testCase, cfg_q.qp_solver_backend, 'mathworks_toolbox');
    [~, ~, info_q] = fn_q(x_probe, u_star, 0.0, st_q);
    verifyEqual(testCase, info_q.qp_solver_backend, 'mathworks_toolbox');
end
end

function dx = eval_rhs5_ref(x, u, p, R_star)
dx3 = vehicle_dynamics(x(1:3), u, p, 1.0);
derr = polar_error_kinematics(x(4:5), x(1:3), dx3, R_star);
dx = [dx3; derr];
end
