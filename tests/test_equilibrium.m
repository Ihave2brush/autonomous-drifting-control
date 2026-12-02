function tests = test_equilibrium
%TEST_EQUILIBRIUM Verification suite for S3 steady-state drift equilibria,
% Symbolic 3D/5D analytical linearization, exact ZOH discretization,
% controllability, open-loop equilibrium hold, and solver_backend stub.
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
root = fileparts(fileparts(mfilename('fullpath')));
previous = path;
addpath(fullfile(root, 'config'), fullfile(root, 'models'));
testCase.TestData.cleanup = onCleanup(@() path(previous));
testCase.TestData.root = root;
testCase.TestData.params = load_vehicle_params();
testCase.TestData.proto = jsondecode(fileread(fullfile(root, 'config', 'test_protocol.json')));
testCase.TestData.spec = jsondecode(fileread(fullfile(root, 'config', 'equilibrium_spec.json')));
end

function testNominalEquilibriumSpecAndResiduals(testCase)
p = testCase.TestData.params;
sp = testCase.TestData.spec;
nc = sp.nominal_condition;

verifyEqual(testCase, char(sp.version), '1.0');
res = solve_equilibrium(nc.V_star_m_s, nc.R_star_m, p, ...
    struct('mu_scale', nc.mu_scale, 'direction', char(nc.direction)));

verifyTrue(testCase, res.has_normal);
verifyTrue(testCase, res.has_drift);

% Residual strictly < 1e-10 for both normal and drift equilibria
verifyLessThan(testCase, res.normal.residual_inf, 1e-10);
verifyLessThan(testCase, res.drift.residual_inf, 1e-10);

% Direct Plant RHS residual check
dx_d = vehicle_dynamics(res.drift.x3_star, res.drift.u_star, p, nc.mu_scale);
verifyLessThan(testCase, norm(dx_d, inf), 1e-10);

% Countersteer sign & Gate P2 margin checks
verifyGreaterThan(testCase, res.drift.r_star, 0.0);
verifyLessThan(testCase, res.drift.beta_rad, 0.0);
verifyLessThan(testCase, res.drift.delta_rad, 0.0);
verifyLessThanOrEqual(testCase, abs(res.drift.delta_rad), p.delta_max);
verifyLessThanOrEqual(testCase, res.drift.Fx_r_ratio, 0.90);

% Match frozen config/equilibrium_spec.json
verifyEqual(testCase, res.drift.beta_rad, sp.nominal.drift.beta_rad, 'AbsTol', 1e-10);
verifyEqual(testCase, res.drift.delta_rad, sp.nominal.drift.delta_rad, 'AbsTol', 1e-10);
verifyEqual(testCase, res.drift.Fx_r_N, sp.nominal.drift.Fx_r_N, 'AbsTol', 1e-7);
end

function testAnalyticalVsFiniteDiffJacobian(testCase)
p = testCase.TestData.params;
sp = testCase.TestData.spec;
nc = sp.nominal_condition;

lin_d = linearize_vehicle(sp.nominal.drift.x5_star(:), sp.nominal.drift.u_star(:), ...
    nc.R_star_m, p, struct('mu_scale', nc.mu_scale, 'Ts', sp.Ts_ctrl_s, ...
    'fd_steps', [1e-6, 1e-7], 'check_fd', true));

verifyLessThan(testCase, lin_d.fd_check.max_diff_overall, 1e-7);
verifyLessThan(testCase, max(lin_d.fd_check.max_diff_A3), 1e-7);
verifyLessThan(testCase, max(lin_d.fd_check.max_diff_B3), 1e-7);
verifyLessThan(testCase, max(lin_d.fd_check.max_diff_A5), 1e-7);
verifyLessThan(testCase, max(lin_d.fd_check.max_diff_B5), 1e-7);

% Exact block consistency A3 == A5(1:3,1:3), B3 == B5(1:3,:)
verifyEqual(testCase, lin_d.A3, lin_d.A5(1:3, 1:3), 'AbsTol', 1e-14);
verifyEqual(testCase, lin_d.B3, lin_d.B5(1:3, :), 'AbsTol', 1e-14);

% Exact polar neutral-circle block eigenvalues +- i * (V*/R*)
verifyEqual(testCase, lin_d.A5(4:5, 4:5), [0, -nc.V_star_m_s; nc.V_star_m_s / nc.R_star_m^2, 0], ...
    'AbsTol', 1e-12);
end

function testEigenvaluesAndControllability(testCase)
p = testCase.TestData.params;
sp = testCase.TestData.spec;
nc = sp.nominal_condition;

lin_n = linearize_vehicle(sp.nominal.normal.x5_star(:), sp.nominal.normal.u_star(:), ...
    nc.R_star_m, p, struct('mu_scale', nc.mu_scale, 'Ts', sp.Ts_ctrl_s, 'check_fd', false));
lin_d = linearize_vehicle(sp.nominal.drift.x5_star(:), sp.nominal.drift.u_star(:), ...
    nc.R_star_m, p, struct('mu_scale', nc.mu_scale, 'Ts', sp.Ts_ctrl_s, 'check_fd', false));

% Normal equilibrium: all 3D eigenvalues strictly stable
verifyFalse(testCase, lin_n.is_unstable_3d);
verifyLessThan(testCase, lin_n.max_real_eig_A3, 0.0);

% Drift equilibrium: saddle-unstable (>= 1 Re(lambda) > 0, |lambda_d| > 1)
verifyTrue(testCase, lin_d.is_unstable_3d);
verifyTrue(testCase, lin_d.is_unstable_5d);
verifyGreaterThan(testCase, lin_d.max_real_eig_A3, 0.5);
verifyGreaterThan(testCase, lin_d.max_abs_eig_Ad3, 1.0);

% 3D and 5D full-rank controllable in both continuous and discrete time
verifyTrue(testCase, lin_d.ctrb_3d_cont.is_controllable);
verifyTrue(testCase, lin_d.ctrb_5d_cont.is_controllable);
verifyTrue(testCase, lin_d.ctrb_3d_disc.is_controllable);
verifyTrue(testCase, lin_d.ctrb_5d_disc.is_controllable);
verifyEqual(testCase, lin_d.ctrb_3d_disc.rank_scaled, 3);
verifyEqual(testCase, lin_d.ctrb_5d_disc.rank_scaled, 5);
end

function testZOHDiscretizationAccuracy(testCase)
p = testCase.TestData.params;
sp = testCase.TestData.spec;
nc = sp.nominal_condition;
Ts = sp.Ts_ctrl_s;

lin_d = linearize_vehicle(sp.nominal.drift.x5_star(:), sp.nominal.drift.u_star(:), ...
    nc.R_star_m, p, struct('mu_scale', nc.mu_scale, 'Ts', Ts, 'check_fd', false));

% Verify expm(A5*Ts) == Ad5 and compare linear step response against fine RK4 of linear ODE
verifyEqual(testCase, lin_d.Ad5, expm(lin_d.A5 * Ts), 'AbsTol', 1e-13);
verifyEqual(testCase, lin_d.Ad3, expm(lin_d.A3 * Ts), 'AbsTol', 1e-13);

dx0 = [0.05; -0.08; 0.02; 0.10; -0.01];
du  = [0.01; 120.0];
dx_zoh = lin_d.Ad5 * dx0 + lin_d.Bd5 * du;

% Reference linear ODE integration with 100 RK4 substeps over Ts
x_rk = dx0;
dt_sub = Ts / 100.0;
for k = 1:100
    x_rk = rk4_step(@(z) lin_d.A5 * z + lin_d.B5 * du, x_rk, dt_sub);
end
verifyEqual(testCase, dx_zoh, x_rk, 'AbsTol', 1e-12);

% Compare small-perturbation nonlinear Plant 1-step (Ts) vs linearized (Ad5, Bd5)
eps_s = 1e-4;
x5_eq = sp.nominal.drift.x5_star(:);
u_eq  = sp.nominal.drift.u_star(:);
x5_p  = x5_eq + eps_s * dx0;
u_p   = u_eq  + eps_s * du;
pose0 = polar_error_kinematics('polar_to_global', x5_p(4:5), x5_p(1:3), nc.R_star_m, 0.0);
sim = simulate_open_loop([x5_p(1:3); pose0; x5_p(4:5)], u_p, p, ...
    struct('dt', 0.002, 'T', Ts, 'mu_scale', nc.mu_scale, 'R_star', nc.R_star_m));
dx_nl_end = ([sim.vx(end); sim.vy(end); sim.r(end); sim.e_r_ode(end); sim.e_chi_ode(end)] - x5_eq) / eps_s;
verifyEqual(testCase, dx_nl_end, dx_zoh, 'RelTol', 1e-3, 'AbsTol', 1e-4);
end

function testOpenLoopEquilibriumHoldAndUnstableGrowth(testCase)
p = testCase.TestData.params;
sp = testCase.TestData.spec;
nc = sp.nominal_condition;

x5_eq = sp.nominal.drift.x5_star(:);
u_eq  = sp.nominal.drift.u_star(:);
pose0 = polar_error_kinematics('polar_to_global', [0; 0], x5_eq(1:3), nc.R_star_m, 0.0);
x0_8d = [x5_eq(1:3); pose0; 0; 0];

% 1) Exact equilibrium hold over short window (0.5 s) stays near zero drift (< 1e-9)
sim_hold = simulate_open_loop(x0_8d, u_eq, p, ...
    struct('dt', 0.002, 'T', 0.5, 'mu_scale', nc.mu_scale, 'R_star', nc.R_star_m));
err_hold = max(abs([sim_hold.vx - x5_eq(1), sim_hold.vy - x5_eq(2), ...
                    sim_hold.r  - x5_eq(3), sim_hold.e_r_ode, sim_hold.e_chi_ode]), [], 'all');
verifyLessThan(testCase, err_hold, 1e-9);

% 2) Small perturbation along dominant unstable eigenvector grows at rate exp(lambda_u * t)
lin_d = linearize_vehicle(x5_eq, u_eq, nc.R_star_m, p, ...
    struct('mu_scale', nc.mu_scale, 'Ts', sp.Ts_ctrl_s, 'check_fd', false));
[V_eig, D_eig] = eig(lin_d.A3);
[lam_u, idx_u] = max(real(diag(D_eig)));
v_u = real(V_eig(:, idx_u));
v_u = v_u / norm(v_u);

amp0 = 1e-4;
T_grow = 0.4;
x3_pert = x5_eq(1:3) + amp0 * v_u;
pose_p = polar_error_kinematics('polar_to_global', [0; 0], x3_pert, nc.R_star_m, 0.0);
sim_g = simulate_open_loop([x3_pert; pose_p; 0; 0], u_eq, p, ...
    struct('dt', 0.002, 'T', T_grow, 'mu_scale', nc.mu_scale, 'R_star', nc.R_star_m));
dx_end = [sim_g.vx(end); sim_g.vy(end); sim_g.r(end)] - x5_eq(1:3);
measured_growth = norm(dx_end) / amp0;
expected_growth = exp(lam_u * T_grow);

verifyGreaterThan(testCase, measured_growth, 2.0);
verifyEqual(testCase, measured_growth, expected_growth, 'RelTol', 0.05);
end

function testSolverBackendStubAndMirrorSymmetry(testCase)
p = testCase.TestData.params;
sp = testCase.TestData.spec;
nc = sp.nominal_condition;

% 1) Reserved 'mathworks_toolbox' backend must throw 'drift:ToolboxUnavailable' when fsolve absent
if exist('fsolve', 'file') ~= 2
    verifyError(testCase, @() solve_equilibrium(nc.V_star_m_s, nc.R_star_m, p, ...
        struct('mu_scale', nc.mu_scale, 'solver_backend', 'mathworks_toolbox')), ...
        'drift:ToolboxUnavailable');
end

% 2) CW mirror equilibrium matches CCW with negated beta, delta, r and identical Fx_r
res_ccw = solve_equilibrium(nc.V_star_m_s, nc.R_star_m, p, ...
    struct('mu_scale', nc.mu_scale, 'direction', 'CCW'));
res_cw  = solve_equilibrium(nc.V_star_m_s, nc.R_star_m, p, ...
    struct('mu_scale', nc.mu_scale, 'direction', 'CW'));
verifyTrue(testCase, res_cw.has_drift);
verifyEqual(testCase, res_cw.drift.beta_rad,  -res_ccw.drift.beta_rad,  'AbsTol', 1e-10);
verifyEqual(testCase, res_cw.drift.delta_rad, -res_ccw.drift.delta_rad, 'AbsTol', 1e-10);
verifyEqual(testCase, res_cw.drift.Fx_r_N,     res_ccw.drift.Fx_r_N,    'AbsTol', 1e-7);
end
