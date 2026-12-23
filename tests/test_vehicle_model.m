function tests = test_vehicle_model
%TEST_VEHICLE_MODEL Comprehensive Base-MATLAB verification suite for S2
% 3-DOF nonlinear vehicle dynamics, Option B tire axle wrapper, 5D polar
% error kinematics, RK4 integration, and Exp 2 open-loop physics.
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
root = fileparts(fileparts(mfilename('fullpath')));
previous = path;
addpath(fullfile(root, 'config'), fullfile(root, 'models'));
testCase.TestData.cleanup = onCleanup(@() path(previous));
testCase.TestData.params = load_vehicle_params();
end

function testLoadParamsAndEnvelope(testCase)
p = testCase.TestData.params;
verifyEqual(testCase, char(p.version), '1.0');
verifyEqual(testCase, p.m, 1750.0, 'AbsTol', 1e-12);
verifyEqual(testCase, p.Iz, 2875.0, 'AbsTol', 1e-12);
verifyEqual(testCase, p.L, p.lf + p.lr, 'AbsTol', 1e-12);
verifyEqual(testCase, p.Fz_f, p.m * p.g * p.lr / p.L, 'AbsTol', 1e-10);
verifyEqual(testCase, p.Fz_r, p.m * p.g * p.lf / p.L, 'AbsTol', 1e-10);
% Zero load extrapolation & exact envelope consistency
verifyEqual(testCase, 2.0 * p.front.D_w, p.front.mu_nom * p.Fz_f, 'AbsTol', 1e-10);
verifyEqual(testCase, 2.0 * p.rear.D_w, p.rear.mu_nom * p.Fz_r, 'AbsTol', 1e-10);
% Mild natural understeer from 50.9/49.1 weight distribution
K_us = (p.Fz_f / p.front.C_alpha_axle - p.Fz_r / p.rear.C_alpha_axle) / p.g;
verifyGreaterThan(testCase, K_us, 0.0);
end

function testTireAxleExtensionAndFrictionCircle(testCase)
p = testCase.TestData.params;
% Large slip angles beyond +/-18.56 deg must evaluate smoothly without error
alphas_deg = [-40, -25, -10, 0, 10, 25, 40];
alphas_rad = deg2rad(alphas_deg);
[Fy_f, Fy_r, info] = vehicle_tire_axle(alphas_rad, alphas_rad, 0.0, p, 1.0);
verifyTrue(testCase, all(isfinite(Fy_f)) && all(isfinite(Fy_r)));
% Odd symmetry
verifyEqual(testCase, Fy_f, -fliplr(Fy_f), 'AbsTol', 1e-10);
verifyEqual(testCase, Fy_r, -fliplr(Fy_r), 'AbsTol', 1e-10);
% Out-of-domain flags: |-40|, |-25|, |25|, |40| exceed 18.558 deg (4 of 7)
verifyEqual(testCase, info.alpha_f_out_count, 4);
verifyEqual(testCase, info.alpha_r_out_count, 4);
verifyEqual(testCase, info.alpha_f_extrap_ratio, 4 / 7, 'AbsTol', 1e-12);

% Plant longitudinal saturation when mu_scale < 1 and smooth floor epsilon_F_ratio=0.05
mu_sc = 0.70;
q_r = mu_sc * p.rear.mu_nom * p.Fz_r;
[~, Fy_r_sat, info_sat] = vehicle_tire_axle(0.1, 0.1, 1.3 * q_r, p, mu_sc);
verifyEqual(testCase, info_sat.Fx_r_eff, q_r, 'AbsTol', 1e-10);
verifyTrue(testCase, info_sat.Fx_r_saturated_by_plant);
verifyEqual(testCase, info_sat.Fy_r_cap, p.epsilon_F_ratio * q_r, 'RelTol', 1e-12);
verifyGreaterThan(testCase, Fy_r_sat, 0.0);

% Negative Fx_r command saturated to 0 in plant
[~, ~, info_neg] = vehicle_tire_axle(0.1, 0.1, -500.0, p, 1.0);
verifyEqual(testCase, info_neg.Fx_r_eff, 0.0, 'AbsTol', 1e-12);
verifyTrue(testCase, info_neg.Fx_r_saturated_by_plant);
end

function testHandCalculatedDynamicsForceMoment(testCase)
p = testCase.TestData.params;
x3 = [11.0; -2.5; 0.6];
u  = [-0.2; 5000.0];
mu_sc = 0.85;
[dx, diag] = vehicle_dynamics(x3, u, p, mu_sc);

% Independent hand calculation
vx = x3(1); vy = x3(2); r = x3(3);
delta = u(1); Fx_r = u(2);
vxf = vx * cos(delta) + (vy + p.lf * r) * sin(delta);
vyf = -vx * sin(delta) + (vy + p.lf * r) * cos(delta);
af = -atan2(vyf, vxf);
ar = -atan2(vy - p.lr * r, vx);

Df = mu_sc * p.front.mu_nom * p.Fz_f;
qr = mu_sc * p.rear.mu_nom * p.Fz_r;
Fx_eff = min(max(Fx_r, 0), qr);
Fy_rcap = sqrt(max(qr^2 - Fx_eff^2, (p.epsilon_F_ratio * qr)^2));
zf = p.front.B * af;
zr = p.rear.B * ar;
Fyf = Df * sin(p.front.C * atan(zf - p.front.E * (zf - atan(zf))));
Fyr = Fy_rcap * sin(p.rear.C * atan(zr - p.rear.E * (zr - atan(zr))));

Fxf_b = -Fyf * sin(delta);
Fyf_b =  Fyf * cos(delta);
dx_exp = [(Fxf_b + Fx_eff) / p.m + r * vy; ...
          (Fyf_b + Fyr) / p.m - r * vx; ...
          (p.lf * Fyf_b - p.lr * Fyr) / p.Iz];

verifyEqual(testCase, dx, dx_exp, 'AbsTol', 1e-12);
verifyEqual(testCase, diag.alpha_f, af, 'AbsTol', 1e-12);
verifyEqual(testCase, diag.alpha_r, ar, 'AbsTol', 1e-12);
end

function testSignSelfConsistency(testCase)
p = testCase.TestData.params;
% 1) CCW left turn (delta > 0) from straight motion -> alpha_f > 0, Fy_f > 0, dr > 0, r > 0
[dx_left, diag_left] = vehicle_dynamics([12.0; 0.0; 0.0], [deg2rad(5.0); 1000.0], p, 1.0);
verifyGreaterThan(testCase, diag_left.alpha_f, 0.0);
verifyGreaterThan(testCase, diag_left.Fy_f, 0.0);
verifyGreaterThan(testCase, diag_left.Fy_f_body, 0.0);
verifyLessThan(testCase, diag_left.Fx_f_body, 0.0);
verifyGreaterThan(testCase, dx_left(3), 0.0);

sim_left = simulate_open_loop([12; 0; 0; 0; 0; 0], [deg2rad(5.0); 1000.0], p, ...
    struct('dt', 0.002, 'T', 1.0));
verifyGreaterThan(testCase, sim_left.r(end), 0.0);
verifyGreaterThan(testCase, sim_left.Y(end), 0.0);
verifyGreaterThan(testCase, sim_left.psi(end), 0.0);

% 2) Steady CCW drift sign check: r > 0, beta < 0, countersteer delta < 0
x3_drift = [11.0; -4.5; 0.48]; % beta ≈ -22.2 deg < 0, r > 0
[~, diag_drift] = vehicle_dynamics(x3_drift, [deg2rad(-12.0); 4500.0], p, 1.0);
verifyLessThan(testCase, diag_drift.beta, 0.0);
verifyGreaterThan(testCase, diag_drift.alpha_r, 0.0);
verifyGreaterThan(testCase, diag_drift.Fy_r, 0.0);
verifyGreaterThan(testCase, diag_drift.Fy_f, 0.0);
verifyGreaterThan(testCase, diag_drift.Fy_f_body, 0.0);
end

function testZeroSteerStraightAcceleration(testCase)
p = testCase.TestData.params;
vx0 = 10.0;
Fx_r = 3500.0;
T = 2.0;
sim = simulate_open_loop([vx0; 0; 0; 0; 0; 0], [0.0; Fx_r], p, ...
    struct('dt', 0.002, 'T', T));
a_x = Fx_r / p.m;
verifyEqual(testCase, sim.vy, zeros(size(sim.t)), 'AbsTol', 1e-12);
verifyEqual(testCase, sim.r, zeros(size(sim.t)), 'AbsTol', 1e-12);
verifyEqual(testCase, sim.Y, zeros(size(sim.t)), 'AbsTol', 1e-12);
verifyEqual(testCase, sim.psi, zeros(size(sim.t)), 'AbsTol', 1e-12);
verifyEqual(testCase, sim.vx, vx0 + a_x * sim.t, 'AbsTol', 1e-10);
verifyEqual(testCase, sim.X, vx0 * sim.t + 0.5 * a_x * sim.t.^2, 'AbsTol', 1e-9);
end

function testLeftRightMirrorSymmetry(testCase)
p = testCase.TestData.params;
x0_L = [12.0; -1.2;  0.35; 5.0;  2.0;  0.4];
x0_R = [12.0;  1.2; -0.35; 5.0; -2.0; -0.4];
u_L = @(t, ~) [deg2rad(6.0 * sin(2 * t) - 4.0); 3200.0 + 1000.0 * cos(t)];
u_R = @(t, ~) [-deg2rad(6.0 * sin(2 * t) - 4.0); 3200.0 + 1000.0 * cos(t)];

opts = struct('dt', 0.002, 'T', 3.0, 'zoh_per_step', true);
sim_L = simulate_open_loop(x0_L, u_L, p, opts);
sim_R = simulate_open_loop(x0_R, u_R, p, opts);

verifyEqual(testCase, sim_L.vx,  sim_R.vx,  'AbsTol', 1e-11);
verifyEqual(testCase, sim_L.vy, -sim_R.vy,  'AbsTol', 1e-11);
verifyEqual(testCase, sim_L.r,  -sim_R.r,   'AbsTol', 1e-11);
verifyEqual(testCase, sim_L.X,   sim_R.X,   'AbsTol', 1e-11);
verifyEqual(testCase, sim_L.Y,  -sim_R.Y,   'AbsTol', 1e-11);
verifyEqual(testCase, sim_L.psi,-sim_R.psi, 'AbsTol', 1e-11);
verifyEqual(testCase, sim_L.Fy_f, -sim_R.Fy_f, 'AbsTol', 1e-10);
verifyEqual(testCase, sim_L.Fy_r, -sim_R.Fy_r, 'AbsTol', 1e-10);
end

function testLowSpeedSteadyCorneringUndersteer(testCase)
p = testCase.TestData.params;
% Mild cornering at V ~ 10 m/s, delta = +2 deg, tiny Fx_r to balance turning drag
delta = deg2rad(2.0);
% Use simple feedback on Fx_r just to hold constant vx = 10 m/s in open steering
u_fn = @(~, x) [delta; max(0.0, 200.0 * (10.0 - x(1)))];
sim = simulate_open_loop([10.0; 0.0; 0.0; 0.0; 0.0; 0.0], u_fn, p, ...
    struct('dt', 0.002, 'T', 8.0, 'zoh_per_step', true));

% Near steady state at t = 8 s:
af_ss = sim.alpha_f(end);
ar_ss = sim.alpha_r(end);
r_ss  = sim.r(end);
V_ss  = sim.V(end);
r_neutral = (V_ss / p.L) * tan(delta);

% Understeer property: alpha_f > alpha_r > 0 and steady yaw rate < kinematic neutral
verifyGreaterThan(testCase, af_ss, ar_ss);
verifyGreaterThan(testCase, ar_ss, 0.0);
verifyLessThan(testCase, r_ss, r_neutral);
verifyGreaterThan(testCase, r_ss, 0.8 * r_neutral);
% Both axles well within official linear/small-slip domain
verifyEqual(testCase, sim.alpha_f_extrap_ratio, 0.0);
verifyEqual(testCase, sim.alpha_r_extrap_ratio, 0.0);
end

function testHighFxPowerOversteerProgression(testCase)
p = testCase.TestData.params;
q_r = p.rear.mu_nom * p.Fz_r;
ratios = [0.10, 0.40, 0.70, 0.90];
peak_beta = zeros(size(ratios));
fy_caps = zeros(size(ratios));

for k = 1:numel(ratios)
    sim = simulate_open_loop([12; 0; 0; 0; 0; 0], [deg2rad(8.0); ratios(k) * q_r], ...
        p, struct('dt', 0.002, 'T', 10.0));
    peak_beta(k) = max(abs(sim.beta_deg));
    fy_caps(k) = sim.Fy_r_cap(1);
    verifyTrue(testCase, all(isfinite(sim.x(:))));
end

% Rear available lateral capacity strictly decreases as Fx_r increases
verifyLessThan(testCase, diff(fy_caps), zeros(1, numel(ratios) - 1));
% Peak sideslip at high drive (0.90) is dramatically larger than at low drive (0.10)
verifyLessThan(testCase, peak_beta(1), 15.0);
verifyGreaterThan(testCase, peak_beta(end), 45.0);
verifyGreaterThan(testCase, peak_beta(end), 4.0 * peak_beta(1));
end

function testStepSizeConvergence(testCase)
p = testCase.TestData.params;
R_star = 25.0;
pose0 = polar_error_kinematics('polar_to_global', [1.0; 0.05], [11.5; -1.5; 0.4], R_star, 0.0);
x0 = [11.5; -1.5; 0.4; pose0; 1.0; 0.05];
u_fn = @(t, ~) [deg2rad(8.0 * sin(1.5 * t) - 6.0); 3500.0 + 1800.0 * cos(2.0 * t)];

sim_coarse = simulate_open_loop(x0, u_fn, p, ...
    struct('dt', 0.002, 'T', 5.0, 'R_star', R_star, 'zoh_per_step', false));
sim_fine = simulate_open_loop(x0, u_fn, p, ...
    struct('dt', 0.0005, 'T', 5.0, 'R_star', R_star, 'zoh_per_step', false));

max_err = max(abs(sim_coarse.x - sim_fine.x(1:4:end, :)), [], 'all');
verifyLessThan(testCase, max_err, 1e-4);
end

function testPolarGlobalEquivalence(testCase)
p = testCase.TestData.params;
R_star = 25.0;

% 1) Round-trip conversion across multiple quadrants and offsets
for theta = [-2.5, -0.7, 0.0, 1.2, 2.9]
    err_in = [2.3; -0.18];
    x3_in = [11.2; -3.1; 0.5];
    pose = polar_error_kinematics('polar_to_global', err_in, x3_in, R_star, theta);
    [er_out, echi_out, aux] = polar_error_kinematics('global_to_polar', pose, x3_in, R_star);
    verifyEqual(testCase, er_out, err_in(1), 'AbsTol', 1e-12);
    verifyEqual(testCase, echi_out, err_in(2), 'AbsTol', 1e-12);
    verifyEqual(testCase, aux.theta, theta, 'AbsTol', 1e-12);
end

% 2) Coupled 8D ODE integration equivalence vs global (X, Y, psi)
% Forward drifting/cornering excitation around R_star = 25 m
pose0 = polar_error_kinematics('polar_to_global', [1.5; -0.08], [11.8; -2.0; 0.45], R_star, 0.7);
x0_8d = [11.8; -2.0; 0.45; pose0; 1.5; -0.08];
u_fn = @(t, ~) [deg2rad(5.0 * cos(0.9 * t) - 2.0); 1800.0 + 600.0 * sin(0.8 * t)];

sim = simulate_open_loop(x0_8d, u_fn, p, ...
    struct('dt', 0.002, 'T', 6.0, 'R_star', R_star, 'zoh_per_step', true));

verifyGreaterThan(testCase, min(sim.V), 4.0);
verifyLessThan(testCase, sim.polar_er_max_diff, 1e-6);
verifyLessThan(testCase, sim.polar_echi_max_diff, 1e-6);
end

function testOutOfDomainAlphaTelemetry(testCase)
p = testCase.TestData.params;
q_r = p.rear.mu_nom * p.Fz_r;

% Mild turn: stays strictly inside +/-18.56 deg
sim_mild = simulate_open_loop([12; 0; 0; 0; 0; 0], [deg2rad(2.0); 500.0], p, ...
    struct('dt', 0.002, 'T', 3.0));
verifyEqual(testCase, sim_mild.alpha_f_out_count, 0);
verifyEqual(testCase, sim_mild.alpha_r_out_count, 0);
verifyEqual(testCase, sim_mild.alpha_f_extrap_ratio, 0.0);
verifyEqual(testCase, sim_mild.alpha_r_extrap_ratio, 0.0);

% High-Fx oversteer: exceeds +/-18.56 deg smoothly and tracks counts accurately
sim_big = simulate_open_loop([12; 0; 0; 0; 0; 0], [deg2rad(8.0); 0.90 * q_r], p, ...
    struct('dt', 0.002, 'T', 6.0));
verifyGreaterThan(testCase, sim_big.alpha_r_out_count, 0);
verifyGreaterThan(testCase, sim_big.alpha_r_extrap_ratio, 0.0);
verifyEqual(testCase, sim_big.alpha_r_out_count, ...
    sum(abs(sim_big.alpha_r) > p.alpha_official_max_rad));
verifyEqual(testCase, sim_big.alpha_f_out_count, ...
    sum(abs(sim_big.alpha_f) > p.alpha_official_max_rad));
end
