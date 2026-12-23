function tests = test_eval_harness
%TEST_EVAL_HARNESS Comprehensive Base-MATLAB + Simulink verification suite
% for P2.4 unified actuator limits, closed-loop simulation engine, 9-metric
% evaluation harness, standardized CSV/JSON outputs, and Simulink parity.
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
root = fileparts(fileparts(mfilename('fullpath')));
previous = path;
addpath(fullfile(root, 'config'), fullfile(root, 'models'), ...
    fullfile(root, 'eval'), fullfile(root, 'simulink'));
testCase.TestData.root = root;
testCase.TestData.cleanup = onCleanup(@() path(previous));
testCase.TestData.params = load_vehicle_params(fullfile(root, 'config', 'vehicle_params.json'));
testCase.TestData.protocol = jsondecode(fileread(fullfile(root, 'config', 'test_protocol.json')));
testCase.TestData.schema = jsondecode(fileread(fullfile(root, 'config', 'eval_schema.json')));
end

% -------------------------------------------------------------------------
% 1. Actuator Rate & Amplitude Limits + Saturation Flags
% -------------------------------------------------------------------------
function testActuatorRateAndAmplitudeLimits(testCase)
p = testCase.TestData.params;
Ts = 0.02;
max_dd = p.delta_rate_max * Ts;  % 1.8 deg in rad
max_dF = p.Fx_r_rate_max * Ts;   % 300 N

% 1a) Strictly interior command -> unchanged, zero saturation flags
u_prev = [deg2rad(-10.0); 4000.0];
u_cmd  = [deg2rad(-10.5); 4120.0];
[u_app, sf] = apply_actuator_limits(u_cmd, u_prev, p, Ts);
verifyEqual(testCase, u_app, u_cmd, 'AbsTol', 1e-12);
verifyFalse(testCase, sf.delta_amp_sat);
verifyFalse(testCase, sf.delta_rate_sat);
verifyFalse(testCase, sf.Fx_amp_sat);
verifyFalse(testCase, sf.Fx_rate_sat);
verifyFalse(testCase, sf.any_sat);

% 1b) Rate-limited only (both channels step far, stay inside amplitude bounds)
u_prev = [0.0; 3000.0];
u_cmd  = [deg2rad(20.0); 7000.0];
[u_app, sf] = apply_actuator_limits(u_cmd, u_prev, p, Ts);
verifyEqual(testCase, u_app(1), max_dd, 'AbsTol', 1e-12);
verifyEqual(testCase, u_app(2), 3000.0 + max_dF, 'AbsTol', 1e-10);
verifyFalse(testCase, sf.delta_amp_sat);
verifyTrue(testCase, sf.delta_rate_sat);
verifyFalse(testCase, sf.Fx_amp_sat);
verifyTrue(testCase, sf.Fx_rate_sat);

% 1c) Amplitude-limited only (near upper bounds within rate step)
u_prev = [deg2rad(34.5); 8400.0];
u_cmd  = [deg2rad(42.0); 9500.0];
[u_app, sf] = apply_actuator_limits(u_cmd, u_prev, p, Ts);
verifyEqual(testCase, u_app(1), p.delta_max, 'AbsTol', 1e-12);
verifyEqual(testCase, u_app(2), p.Fx_r_max_nominal, 'AbsTol', 1e-10);
verifyEqual(testCase, p.Fx_r_max_nominal, 8500.0, 'AbsTol', 1e-10);
verifyTrue(testCase, sf.delta_amp_sat);
verifyFalse(testCase, sf.delta_rate_sat);
verifyTrue(testCase, sf.Fx_amp_sat);
verifyFalse(testCase, sf.Fx_rate_sat);

% 1d) Negative steering & zero Fx lower bounds
u_prev = [deg2rad(-34.2); 120.0];
u_cmd  = [deg2rad(-40.0); -500.0];
[u_app, sf] = apply_actuator_limits(u_cmd, u_prev, p, Ts);
verifyEqual(testCase, u_app(1), p.delta_min, 'AbsTol', 1e-12);
verifyEqual(testCase, u_app(2), 0.0, 'AbsTol', 1e-12);
verifyTrue(testCase, sf.delta_amp_sat);
verifyFalse(testCase, sf.delta_rate_sat);
verifyTrue(testCase, sf.Fx_amp_sat);
verifyFalse(testCase, sf.Fx_rate_sat);

% 1e) Simultaneous rate AND amplitude saturation
u_prev = [deg2rad(33.2); 8200.0];
u_cmd  = [deg2rad(50.0); 9999.0];
[u_app, sf] = apply_actuator_limits(u_cmd, u_prev, p, Ts);
verifyEqual(testCase, u_app(1), p.delta_max, 'AbsTol', 1e-12);
verifyEqual(testCase, u_app(2), 8500.0, 'AbsTol', 1e-10);
verifyTrue(testCase, sf.delta_amp_sat);
verifyTrue(testCase, sf.delta_rate_sat);
verifyTrue(testCase, sf.Fx_amp_sat);
verifyTrue(testCase, sf.Fx_rate_sat);

% 1f) Nonfinite preservation (NaN must NOT be masked by min/max)
[u_nan, sf_nan] = apply_actuator_limits([NaN; 4000.0], [0.0; 4000.0], p, Ts);
verifyTrue(testCase, isnan(u_nan(1)));
verifyTrue(testCase, sf_nan.nonfinite);
end

% -------------------------------------------------------------------------
% 2. Closed-Loop Engine: 5D->8D Init, Actuator Enforcement, Warmup & Timing
% -------------------------------------------------------------------------
function testClosedLoopEngineAndActuatorEnforcement(testCase)
p = testCase.TestData.params;
R_star = 25.0;

% Wild controller commanding extreme values beyond limits to verify strict enforcement
ctrl_wild = @(x5, u_prev, t, cs) wild_controller(x5, u_prev, t, cs);
x0_5d = [11.8; -1.2; 0.45; 0.8; 0.04];
opts = struct( ...
    'T_sim', 2.0, ...
    'R_star', R_star, ...
    'u_init', [0.0; 2000.0], ...
    'warmup_calls', 3, ...
    'enforce_termination', false, ...
    'apply_limits', true);

sim = run_closed_loop_sim(x0_5d, ctrl_wild, struct('calls', 0), p, opts);

% 2.0 s / 0.02 s = 100 control steps, 101 logged samples
verifyEqual(testCase, sim.n_ctrl_exec, 100);
verifyEqual(testCase, numel(sim.t), 101);
% Warmup calls ran on a separate copy, so ctrl_state_final.calls == 100
verifyEqual(testCase, sim.ctrl_state_final.calls, 100);

% Initial 5D -> 8D consistency: X0 = R* + e_r0, Y0 = 0, psi0 = pi/2 + e_chi0 - beta0
beta0 = atan2(x0_5d(2), x0_5d(1));
psi0_exp = polar_error_kinematics('wrap_angle', 0.5 * pi + x0_5d(5) - beta0);
verifyEqual(testCase, sim.X(1), R_star + x0_5d(4), 'AbsTol', 1e-12);
verifyEqual(testCase, sim.Y(1), 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, sim.psi(1), psi0_exp, 'AbsTol', 1e-12);
verifyLessThan(testCase, sim.polar_er_max_diff, 1e-6);
verifyLessThan(testCase, sim.polar_echi_max_diff, 1e-6);

% Strictly verify physical limits on EVERY executed step
n_c = sim.n_ctrl_exec;
d_app = sim.delta_applied_rad(1:n_c);
f_app = sim.Fx_r_applied_N(1:n_c);
verifyLessThanOrEqual(testCase, max(abs(d_app)), p.delta_max + 1e-12);
verifyGreaterThanOrEqual(testCase, min(f_app), p.Fx_r_min - 1e-12);
verifyLessThanOrEqual(testCase, max(f_app), p.Fx_r_max_nominal + 1e-9);
verifyLessThanOrEqual(testCase, max(abs(diff([0.0; d_app]))), p.delta_rate_max * 0.02 + 1e-12);
verifyLessThanOrEqual(testCase, max(abs(diff([2000.0; f_app]))), p.Fx_r_rate_max * 0.02 + 1e-9);
verifyTrue(testCase, any(sim.sat_delta_rate(1:n_c)));
verifyTrue(testCase, any(sim.sat_Fx_rate(1:n_c)));

% Timing stats valid
t_ms = sim.step_compute_ms(1:n_c);
verifyTrue(testCase, all(isfinite(t_ms)) && all(t_ms >= 0));
end

% -------------------------------------------------------------------------
% 3. Termination Limits (beta, e_r, vx, solver_failure) + Diagnostic Mode
% -------------------------------------------------------------------------
function testTerminationChecksAndDiagnosticMode(testCase)
p = testCase.TestData.params;
proto = testCase.TestData.protocol;
V_s = double(proto.skidpad.V_star);
R_s = double(proto.skidpad.R_star);
ref = struct('beta_star', deg2rad(-12.42), 'r_star', V_s / R_s, 'V_star', V_s, 'R_star', R_s);
ctrl_zero = @(x5, u_p, t, cs) deal([0.0; 1500.0], cs, struct('status', 0));

% 3a) Spin-out beta_exceeded (> 70 deg)
x0_spin = [12.0 * cos(deg2rad(-72.0)); 12.0 * sin(deg2rad(-72.0)); 1.5; 0.0; 0.0];
sim_spin = run_closed_loop_sim(x0_spin, ctrl_zero, struct(), p, struct('T_sim', 5.0));
m_spin = evaluate_run(sim_spin, ref, p, proto);
verifyTrue(testCase, sim_spin.terminated_early);
verifyEqual(testCase, sim_spin.termination_reason, 'beta_exceeded');
verifyEqual(testCase, m_spin.recovery_and_survival.termination_status, 'spinout_beta');
verifyFalse(testCase, m_spin.recovery_and_survival.survived);
verifyFalse(testCase, m_spin.recovery_and_survival.recovered);
verifyTrue(testCase, isnan(m_spin.recovery_and_survival.T_rec_s));

% 3b) Off-track e_r_exceeded (> 6.0 m)
x0_off = [12.0; 0.0; 0.0; 5.8; -0.4]; % heading outward, crosses 6.0 m within steps
sim_off = run_closed_loop_sim(x0_off, ctrl_zero, struct(), p, struct('T_sim', 5.0, 'u_init', [0; 1500]));
m_off = evaluate_run(sim_off, ref, p, proto);
verifyTrue(testCase, sim_off.terminated_early);
verifyEqual(testCase, sim_off.termination_reason, 'e_r_exceeded');
verifyEqual(testCase, m_off.recovery_and_survival.termination_status, 'off_track_er');
verifyFalse(testCase, m_off.recovery_and_survival.survived);

% 3c) Stall vx_too_low (< 2.0 m/s)
x0_stall = [1.8; 0.0; 0.0; 0.0; 0.0];
sim_stall = run_closed_loop_sim(x0_stall, ctrl_zero, struct(), p, struct('T_sim', 5.0));
m_stall = evaluate_run(sim_stall, ref, p, proto);
verifyTrue(testCase, sim_stall.terminated_early);
verifyEqual(testCase, sim_stall.termination_reason, 'vx_too_low');
verifyEqual(testCase, m_stall.recovery_and_survival.termination_status, 'stall_vx');

% 3d) Solver failure (controller throws exception)
ctrl_crash = @(x5, u_p, t, cs) crashing_controller(t, cs);
sim_crash = run_closed_loop_sim([12.0; 0.0; 0.0; 0.0; 0.0], ctrl_crash, struct(), p, struct('T_sim', 5.0));
m_crash = evaluate_run(sim_crash, ref, p, proto);
verifyTrue(testCase, sim_crash.terminated_early);
verifyEqual(testCase, sim_crash.termination_reason, 'solver_failure');
verifyEqual(testCase, m_crash.recovery_and_survival.termination_status, 'solver_failure');
verifyFalse(testCase, m_crash.recovery_and_survival.survived);

% 3e) Diagnostic enforce_er_termination = false (LQR-3D center drift visualization)
sim_diag = run_closed_loop_sim(x0_off, ctrl_zero, struct(), p, ...
    struct('T_sim', 2.0, 'u_init', [0; 1500], 'enforce_er_termination', false));
m_diag = evaluate_run(sim_diag, ref, p, proto);
verifyFalse(testCase, sim_diag.terminated_early);       % ran full 2.0 s horizon
verifyEqual(testCase, sim_diag.t(end), 2.0, 'AbsTol', 1e-12);
verifyTrue(testCase, sim_diag.er_limit_exceeded);       % recorded true >6 m excursion
verifyFalse(testCase, m_diag.recovery_and_survival.survived); % honest protocol evaluation
verifyEqual(testCase, m_diag.recovery_and_survival.termination_reason, 'e_r_exceeded');
end

% -------------------------------------------------------------------------
% 4. Recovery Settling Time T_rec: Strict Continuous 1.5 s Hold Logic
% -------------------------------------------------------------------------
function testRecoverySettlingTimeHoldLogic(testCase)
p = testCase.TestData.params;
proto = testCase.TestData.protocol;
V_s = double(proto.skidpad.V_star);
R_s = double(proto.skidpad.R_star);
ref = struct('beta_star', deg2rad(-12.42), 'r_star', V_s / R_s, 'V_star', V_s, 'R_star', R_s);

% Case A: Transient dip into ALL 4 bands for 1.48 s (< 1.50 s) MUST be rejected;
% true recovery begins at t = 4.20 s and holds to 20.0 s.
sim_a = make_synthetic_sim(20.0, 0.02, ref);
% Outside band everywhere initially
sim_a.e_r(:) = 1.2;
% Transient crossing [1.00, 2.48] -> duration = 1.48 s (< 1.50 s)
mask_trans = (sim_a.t >= 1.00 - 1e-9) & (sim_a.t <= 2.48 + 1e-9);
sim_a.e_r(mask_trans) = 0.1;
% True continuous recovery [4.20, 20.00]
mask_rec = (sim_a.t >= 4.20 - 1e-9);
sim_a.e_r(mask_rec) = 0.05;

m_a = evaluate_run(sim_a, ref, p, proto);
verifyTrue(testCase, m_a.recovery_and_survival.survived);
verifyTrue(testCase, m_a.recovery_and_survival.recovered);
verifyEqual(testCase, m_a.recovery_and_survival.T_rec_s, 4.20, 'AbsTol', 1e-9);

% Case B1 (Option A strict settling): holds [2.00, 3.50] then exits at 3.52 s
% -> first_hold_1_5s_s == 2.00, in_band_at_end == false, last_exit_time_s == 3.52,
% -> recovered MUST be false!
sim_b = make_synthetic_sim(20.0, 0.02, ref);
sim_b.e_r(:) = 1.0;
mask_exact = (sim_b.t >= 2.00 - 1e-9) & (sim_b.t <= 3.50 + 1e-9);
sim_b.e_r(mask_exact) = 0.2;
m_b = evaluate_run(sim_b, ref, p, proto);
verifyTrue(testCase, m_b.recovery_and_survival.survived);
verifyFalse(testCase, m_b.recovery_and_survival.recovered);
verifyTrue(testCase, isnan(m_b.recovery_and_survival.T_rec_s));
verifyEqual(testCase, m_b.recovery_and_survival.first_hold_1_5s_s, 2.00, 'AbsTol', 1e-9);
verifyFalse(testCase, m_b.recovery_and_survival.in_band_at_end);
verifyEqual(testCase, m_b.recovery_and_survival.last_exit_time_s, 3.52, 'AbsTol', 1e-9);

% Case B2: Exact 1.50 s terminal hold [18.50, 20.00] MUST be accepted
sim_b2 = make_synthetic_sim(20.0, 0.02, ref);
sim_b2.e_r(:) = 1.0;
sim_b2.e_r(sim_b2.t >= 18.50 - 1e-9) = 0.2;
m_b2 = evaluate_run(sim_b2, ref, p, proto);
verifyTrue(testCase, m_b2.recovery_and_survival.recovered);
verifyTrue(testCase, m_b2.recovery_and_survival.in_band_at_end);
verifyEqual(testCase, m_b2.recovery_and_survival.T_rec_s, 18.50, 'AbsTol', 1e-9);
verifyEqual(testCase, m_b2.recovery_and_survival.final_in_band_duration_s, 1.50, 'AbsTol', 1e-9);

% Case C: Single channel outside tolerance (|r - r*| = 0.085 > 0.08) blocks recovery
sim_c = make_synthetic_sim(20.0, 0.02, ref);
sim_c.r(:) = ref.r_star + 0.085;
m_c = evaluate_run(sim_c, ref, p, proto);
verifyTrue(testCase, m_c.recovery_and_survival.survived);
verifyFalse(testCase, m_c.recovery_and_survival.recovered);
verifyTrue(testCase, isnan(m_c.recovery_and_survival.T_rec_s));

% Case D: Mid-run disturbance at t_ref = 5.0 s; enters band at 7.40 s -> T_rec = 2.40 s
sim_d = make_synthetic_sim(20.0, 0.02, ref);
sim_d.disturbance_time_s = 5.0;
% Disturbed during [5.00, 7.38], settled from 7.40 onward
mask_dist = (sim_d.t >= 5.00 - 1e-9) & (sim_d.t < 7.40 - 1e-9);
sim_d.beta(mask_dist) = ref.beta_star - deg2rad(8.0);
m_d = evaluate_run(sim_d, ref, p, proto);
verifyTrue(testCase, m_d.recovery_and_survival.recovered);
verifyEqual(testCase, m_d.recovery_and_survival.T_rec_s, 2.40, 'AbsTol', 1e-9);

% Case E: Enters only at t = 19.0 s (1.0 s < 1.5 s remaining) -> NOT recovered
sim_e = make_synthetic_sim(20.0, 0.02, ref);
sim_e.e_chi(sim_e.t < 19.0 - 1e-9) = deg2rad(5.0);
m_e = evaluate_run(sim_e, ref, p, proto);
verifyTrue(testCase, m_e.recovery_and_survival.survived);
verifyFalse(testCase, m_e.recovery_and_survival.recovered);
verifyTrue(testCase, isnan(m_e.recovery_and_survival.T_rec_s));
end

% -------------------------------------------------------------------------
% 5. Mid-Run Impulse Injection: Global & Polar Consistency
% -------------------------------------------------------------------------
function testImpulseInjectionGlobalPolarConsistency(testCase)
p = testCase.TestData.params;
R_star = 25.0;
ctrl_hold = @(x5, u_p, t, cs) deal([deg2rad(-5.0); 2500.0], cs, struct('status', 0));
imp = struct('t_s', 1.5, 'd_beta_deg', -12.0, 'd_r_rad_s', 0.5);

opts = struct( ...
    'T_sim', 3.0, ...
    'R_star', R_star, ...
    'u_init', [deg2rad(-5.0); 2500.0], ...
    'impulse', imp, ...
    'enforce_termination', false);

x0_5d = [11.5; -1.8; 0.42; 0.5; 0.02];
sim = run_closed_loop_sim(x0_5d, ctrl_hold, struct(), p, opts);

verifyEqual(testCase, numel(sim.impulse_log), 1);
ev = sim.impulse_log(1);
verifyEqual(testCase, ev.t_s, 1.5, 'AbsTol', 1e-12);

V_pre  = hypot(ev.x_pre(1), ev.x_pre(2));
V_post = hypot(ev.x_post(1), ev.x_post(2));
b_pre  = atan2(ev.x_pre(2), ev.x_pre(1));
b_post = atan2(ev.x_post(2), ev.x_post(1));

% Speed preserved, beta shifted by -12 deg, r shifted by +0.5 rad/s
verifyEqual(testCase, V_post, V_pre, 'AbsTol', 1e-12);
verifyEqual(testCase, polar_error_kinematics('wrap_angle', b_post - b_pre), ...
    deg2rad(-12.0), 'AbsTol', 1e-12);
verifyEqual(testCase, ev.x_post(3) - ev.x_pre(3), 0.5, 'AbsTol', 1e-12);

% Global pose (X,Y,psi) unchanged, e_r unchanged, e_chi shifted by d_beta
verifyEqual(testCase, ev.x_post(4:6), ev.x_pre(4:6), 'AbsTol', 1e-12);
verifyEqual(testCase, ev.x_post(7), ev.x_pre(7), 'AbsTol', 1e-10);
verifyEqual(testCase, polar_error_kinematics('wrap_angle', ev.x_post(8) - ev.x_pre(8)), ...
    deg2rad(-12.0), 'AbsTol', 1e-10);

% Global-to-polar consistency maintained across ENTIRE run including post-impulse
verifyLessThan(testCase, sim.polar_er_max_diff, 1e-6);
verifyLessThan(testCase, sim.polar_echi_max_diff, 1e-6);
end

% -------------------------------------------------------------------------
% 6. Time-Varying Friction Patch (Exp 6B)
% -------------------------------------------------------------------------
function testFrictionPatchTimeVarying(testCase)
p = testCase.TestData.params;
ctrl_const = @(x5, u_p, t, cs) deal([deg2rad(2.0); 3000.0], cs, struct('status', 0));
opts = struct( ...
    'T_sim', 9.0, ...
    'u_init', [deg2rad(2.0); 3000.0], ...
    'mu_patch', struct('t_start_s', 6.0, 't_end_s', 7.5, 'mu_scale_drop', 0.70, 'mu_scale_nominal', 1.0), ...
    'enforce_termination', false);

sim = run_closed_loop_sim([12.0; 0.0; 0.48; 0.0; 0.0], ctrl_const, struct(), p, opts);

in_patch = (sim.t >= 6.0 - 1e-9) & (sim.t < 7.5 - 1e-9);
verifyTrue(testCase, any(in_patch));
verifyEqual(testCase, sim.mu_scale(in_patch), 0.70 * ones(sum(in_patch), 1), 'AbsTol', 1e-12);
verifyEqual(testCase, sim.mu_scale(~in_patch), ones(sum(~in_patch), 1), 'AbsTol', 1e-12);
verifyLessThan(testCase, mean(sim.Fy_r_cap(in_patch)), mean(sim.Fy_r_cap(~in_patch)));
end

% -------------------------------------------------------------------------
% 6c. Per-Axle Localized Pothole Drop (Exp 6C, ADR-013)
% -------------------------------------------------------------------------
function testPerAxlePotholeDropExp6C(testCase)
p = testCase.TestData.params;

% 1) Direct vehicle_tire_axle per-axle isolation check
[Fyf_nom, Fyr_nom, info_nom] = vehicle_tire_axle(0.05, 0.25, 2500.0, p, 1.0);
[Fyf_fd,  Fyr_fd,  info_fd]  = vehicle_tire_axle(0.05, 0.25, 2500.0, p, [0.5, 1.0]);
[Fyf_rd,  Fyr_rd,  info_rd]  = vehicle_tire_axle(0.05, 0.25, 2500.0, p, [1.0, 0.5]);

verifyEqual(testCase, Fyf_fd, 0.5 * Fyf_nom, 'RelTol', 1e-12);
verifyEqual(testCase, Fyr_fd, Fyr_nom, 'RelTol', 1e-12);
verifyEqual(testCase, info_fd.Fy_r_cap, info_nom.Fy_r_cap, 'RelTol', 1e-12);

verifyEqual(testCase, Fyf_rd, Fyf_nom, 'RelTol', 1e-12);
verifyLessThan(testCase, info_rd.Fy_r_cap, 0.5 * info_nom.Fy_r_cap);
verifyLessThan(testCase, abs(Fyr_rd), abs(Fyr_nom));

% 2) Staggered axle patch timing inside run_closed_loop_sim
ctrl_const = @(x5, u_p, t, cs) deal([deg2rad(-5.0); 2400.0], cs, struct('status', 0));
ap = struct( ...
    'front_drop_s', [6.00, 6.20], ...
    'rear_drop_s',  [6.19, 6.39], ...
    'mu_scale_drop_f', 0.50, ...
    'mu_scale_drop_r', 0.50, ...
    'mu_scale_nominal', 1.0);
sim = run_closed_loop_sim([14.5; -3.0; 0.6; 0.0; 0.0], ctrl_const, struct(), p, struct( ...
    'T_sim', 7.0, 'u_init', [deg2rad(-5.0); 2400.0], ...
    'mu_axle_patch', ap, 'enforce_termination', false));

in_f = (sim.t >= 6.00 - 1e-9) & (sim.t < 6.20 - 1e-9);
in_r = (sim.t >= 6.19 - 1e-9) & (sim.t < 6.39 - 1e-9);
verifyTrue(testCase, any(in_f) && any(in_r));
verifyEqual(testCase, sim.mu_scale_f(in_f),  0.50 * ones(sum(in_f), 1),  'AbsTol', 1e-12);
verifyEqual(testCase, sim.mu_scale_f(~in_f), 1.00 * ones(sum(~in_f), 1), 'AbsTol', 1e-12);
verifyEqual(testCase, sim.mu_scale_r(in_r),  0.50 * ones(sum(in_r), 1),  'AbsTol', 1e-12);
verifyEqual(testCase, sim.mu_scale_r(~in_r), 1.00 * ones(sum(~in_r), 1), 'AbsTol', 1e-12);
verifyEqual(testCase, sim.mu_scale, min(sim.mu_scale_f, sim.mu_scale_r), 'AbsTol', 1e-12);
end

% -------------------------------------------------------------------------
% 7. eval_schema.json Field Completeness & Standardized CSV/JSON Output
% -------------------------------------------------------------------------
function testEvalSchemaCompletenessAndSaveOutputs(testCase)
p = testCase.TestData.params;
proto = testCase.TestData.protocol;
schema = testCase.TestData.schema;
V_s = double(proto.skidpad.V_star);
R_s = double(proto.skidpad.R_star);
ref = struct('beta_star', deg2rad(-12.42), 'r_star', V_s / R_s, 'V_star', V_s, 'R_star', R_s);

sim = make_synthetic_sim(20.0, 0.02, ref);
sim.solver_status(10) = -1;
sim.fallback_used(10) = true;
sim.step_compute_ms(1:1000) = linspace(0.1, 2.0, 1000)';
sim.step_compute_ms(500) = 25.0; % 1 overrun (> 20 ms)

eval_opts = struct( ...
    'controller_id', 'LQR-5D', ...
    'experiment_id', 'exp04a', ...
    'case_id', '4A_unit_test', ...
    'solver_backend', 'base_matlab');
metrics = evaluate_run(sim, ref, p, proto, eval_opts);

tmp_dir = tempname;
mkdir(tmp_dir);
c_tmp = onCleanup(@() rmdir(tmp_dir, 's'));

paths = save_run_outputs(sim, metrics, tmp_dir, 'unit_test');
verifyEqual(testCase, exist(paths.csv_path, 'file'), 2);
verifyEqual(testCase, exist(paths.json_path, 'file'), 2);

% Verify JSON has all 11 required metadata fields
decoded = jsondecode(fileread(paths.json_path));
req_meta = fieldnames(schema.metrics_json.required_metadata_fields);
for i = 1:numel(req_meta)
    verifyTrue(testCase, isfield(decoded, req_meta{i}), ...
        sprintf('Missing metadata field: %s', req_meta{i}));
end

% Verify JSON has all 9 metric groups and EVERY leaf field in eval_schema.json
schema_groups = fieldnames(schema.metrics_json.nine_metric_groups);
for g = 1:numel(schema_groups)
    raw_grp = schema_groups{g};
    % Strip MATLAB-decoded 'x1_' prefix from JSON '1_path_tracking' -> 'path_tracking'
    clean_grp = regexprep(raw_grp, '^x?\d+_', '');
    verifyTrue(testCase, isfield(decoded, clean_grp), ...
        sprintf('Missing metric group: %s', clean_grp));
    leaf_fields = fieldnames(schema.metrics_json.nine_metric_groups.(raw_grp));
    for f = 1:numel(leaf_fields)
        verifyTrue(testCase, isfield(decoded.(clean_grp), leaf_fields{f}), ...
            sprintf('Missing field %s.%s', clean_grp, leaf_fields{f}));
    end
end

% Verify RL placeholder fields encoded as JSON null ([] in MATLAB jsondecode)
verifyFalse(testCase, decoded.rl_training_cost.applicable);
verifyTrue(testCase, isempty(decoded.rl_training_cost.num_envs));
verifyTrue(testCase, isempty(decoded.rl_training_cost.gpu_device));

% Verify infeasible/fallback & overrun counts
verifyEqual(testCase, decoded.saturation_and_feasibility.solver_infeasible_steps, 1);
verifyEqual(testCase, decoded.saturation_and_feasibility.solver_fallback_steps, 1);
verifyEqual(testCase, decoded.compute_time.overrun_ratio_gt_Ts, 1 / 1000, 'AbsTol', 1e-12);

% Verify CSV header matches ALL 30 columns of eval_schema.json (v1.1) in exact order
fid = fopen(paths.csv_path, 'r');
header_line = fgetl(fid);
fclose(fid);
csv_cols = strsplit(strtrim(header_line), ',');
expected_cols = arrayfun(@(c) char(c.name), schema.timeseries_csv.columns, 'UniformOutput', false)';
verifyEqual(testCase, numel(csv_cols), 30);
verifyEqual(testCase, csv_cols, expected_cols);

% Verify all numeric CSV values are finite
tbl = readtable(paths.csv_path);
verifyEqual(testCase, height(tbl), numel(sim.t));
num_mat = table2array(tbl);
verifyTrue(testCase, all(isfinite(num_mat(:))));

clear c_tmp;
end

% -------------------------------------------------------------------------
% 8. Simulink vs MATLAB RK4 Open-Loop & Closed-Loop Parity (< 1e-6)
% -------------------------------------------------------------------------
function testSimulinkParity(testCase)
% A clean checkout has no saved Exp 2 traces. Never replace an existing run.
root = testCase.TestData.root;
if ~isfolder(fullfile(root, 'results', 'exp02_plant'))
    addpath(fullfile(root, 'experiments', 'exp02_plant'));
    run_exp02();
end
report = verify_simulink_parity(false);
verifyTrue(testCase, report.open_loop_parity.passed);
verifyLessThan(testCase, report.open_loop_parity.max_8d_state_err, 1e-6);
verifyTrue(testCase, report.closed_loop_parity.passed);
verifyLessThan(testCase, report.closed_loop_parity.max_8d_state_err, 1e-6);
verifyLessThan(testCase, report.closed_loop_parity.max_u_applied_err, 1e-10);
verifyEqual(testCase, report.closed_loop_parity.sat_flag_mismatch_steps, 0);
end

% -------------------------------------------------------------------------
% 9. Domain-Bounded 2D Trapezoidal RoA Area (max 144.0 deg*rad/s)
% -------------------------------------------------------------------------
function testTrapezoidalRoAAreaDomainBounded(testCase)
e5a = testCase.TestData.protocol.experiments.exp05a_roa_grid;
bg = double(e5a.d_beta0_deg_grid(:))';
rg = double(e5a.d_r0_rad_s_grid(:))';
nb = numel(bg);
nr = numel(rg);

[a_all, dom] = compute_roa_area_trapz(bg, rg, ones(nr, nb));
[a_zero, ~]  = compute_roa_area_trapz(bg, rg, zeros(nr, nb));
verifyEqual(testCase, dom, 144.0, 'AbsTol', 1e-12);
verifyEqual(testCase, a_all, 144.0, 'AbsTol', 1e-12);
verifyEqual(testCase, a_zero, 0.0, 'AbsTol', 1e-12);

% Verify single interior (1.0), edge (0.5), and corner (0.25) cell weights
M_int = zeros(nr, nb); M_int(7, 7) = 1;
M_edg = zeros(nr, nb); M_edg(1, 7) = 1;
M_cor = zeros(nr, nb); M_cor(1, 1) = 1;
verifyEqual(testCase, compute_roa_area_trapz(bg, rg, M_int), 1.00, 'AbsTol', 1e-12);
verifyEqual(testCase, compute_roa_area_trapz(bg, rg, M_edg), 0.50, 'AbsTol', 1e-12);
verifyEqual(testCase, compute_roa_area_trapz(bg, rg, M_cor), 0.25, 'AbsTol', 1e-12);

% Verify vector input matches matrix input
v_edg = reshape(M_edg.', [], 1);
verifyEqual(testCase, compute_roa_area_trapz(bg, rg, v_edg), 0.50, 'AbsTol', 1e-12);
end

% -------------------------------------------------------------------------
% 10. Step-1 Rate RMS (#3) & Incomplete SS Window Flag (#8) & 500 Hz Substep (#9)
% -------------------------------------------------------------------------
function testStepOneRateAndIncompleteSSAndSubstep(testCase)
p = testCase.TestData.params;
proto = testCase.TestData.protocol;
V_s = double(proto.skidpad.V_star);
R_s = double(proto.skidpad.R_star);
ref = struct('beta_star', deg2rad(-12.42), 'r_star', V_s / R_s, 'V_star', V_s, 'R_star', R_s);

% (#3) Step-1 jump from u_init to constant u_1 MUST be reflected in rate RMS
sim_r = make_synthetic_sim(2.0, 0.02, ref);
sim_r.u_init = [deg2rad(-10.0); 4000.0];
sim_r.delta_applied_rad(:) = deg2rad(-11.8); % -1.8 deg jump in 0.02 s => 90 deg/s on step 1, 0 thereafter
sim_r.Fx_r_applied_N(:) = 4300.0;            % +300 N jump in 0.02 s => 15000 N/s on step 1, 0 thereafter
m_r = evaluate_run(sim_r, ref, p, proto);
verifyEqual(testCase, m_r.control_effort_and_smoothness.delta_rate_peak_abs_deg_s, 90.0, 'AbsTol', 1e-9);
verifyEqual(testCase, m_r.control_effort_and_smoothness.delta_rate_rms_deg_s, 90.0 / sqrt(100), 'AbsTol', 1e-9);
verifyEqual(testCase, m_r.control_effort_and_smoothness.Fx_r_rate_peak_abs_N_s, 15000.0, 'AbsTol', 1e-6);
verifyEqual(testCase, m_r.control_effort_and_smoothness.Fx_r_rate_rms_N_s, 15000.0 / sqrt(100), 'AbsTol', 1e-6);

% (#8) Early termination at t=11.0 s marks ss_window_complete == false
sim_inc = make_synthetic_sim(11.0, 0.02, ref);
sim_inc.terminated_early = true;
sim_inc.termination_reason = 'e_r_exceeded';
sim_inc.termination_time_s = 11.0;
m_inc = evaluate_run(sim_inc, ref, p, proto);
verifyFalse(testCase, m_inc.path_tracking.ss_window_complete);
verifyEqual(testCase, m_inc.path_tracking.ss_window_actual_s, [5.0, 11.0], 'AbsTol', 1e-9);

% (#9) 500 Hz substep termination triggers immediately inside RK4 substep
ctrl_zero = @(x5, u_p, t, cs) deal([0.0; 1500.0], cs, struct('status', 0));
x0_edge = [14.0; 0.0; 0.0; 5.99; -0.5]; % crosses e_r > 6.0 m on substep 1 (t=0.002 s < 0.02 s)
sim_sub = run_closed_loop_sim(x0_edge, ctrl_zero, struct(), p, struct('T_sim', 1.0, 'u_init', [0; 1500]));
verifyTrue(testCase, sim_sub.terminated_early);
verifyTrue(testCase, sim_sub.substep_terminated);
verifyLessThan(testCase, sim_sub.termination_time_s, 0.02);
verifyEqual(testCase, sim_sub.termination_reason, 'e_r_exceeded');
end

% =========================================================================
% Test Helpers
% =========================================================================
function [u_cmd, cs, info] = wild_controller(~, ~, t, cs)
cs.calls = cs.calls + 1;
if mod(cs.calls, 2) == 1
    u_cmd = [2.0; 50000.0];
else
    u_cmd = [-2.0; -5000.0];
end
info = struct('status', 0, 'iterations', 1, ...
    'solver_backend', 'base_matlab', 'fallback_used', false);
if t < 0
    info.status = -1;
end
end

function [u_cmd, cs, info] = crashing_controller(t, cs)
if t >= 0.1
    error('test:SimulatedSolverCrash', 'Simulated fatal solver crash.');
end
u_cmd = [0.0; 1000.0];
info = struct('status', 0);
end

function sim = make_synthetic_sim(T_sim, Ts, ref)
N = round(T_sim / Ts);
M = N + 1;
t = (0:N)' * Ts;
vx = ref.V_star * cos(ref.beta_star) * ones(M, 1);
vy = ref.V_star * sin(ref.beta_star) * ones(M, 1);
theta = (ref.V_star / ref.R_star) * t;

sim = struct();
sim.t = t;
sim.dt_sim = 0.002;
sim.Ts_ctrl = Ts;
sim.n_ctrl_exec = N;
sim.vx = vx;
sim.vy = vy;
sim.r = ref.r_star * ones(M, 1);
sim.V = ref.V_star * ones(M, 1);
sim.beta = ref.beta_star * ones(M, 1);
sim.beta_deg = rad2deg(sim.beta);
sim.X = ref.R_star * cos(theta);
sim.Y = ref.R_star * sin(theta);
sim.psi = polar_error_kinematics('wrap_angle', theta + 0.5 * pi - ref.beta_star);
sim.e_r = zeros(M, 1);
sim.e_chi = zeros(M, 1);
sim.delta_cmd_rad = deg2rad(-12.0) * ones(M, 1);
sim.delta_applied_rad = deg2rad(-12.0) * ones(M, 1);
sim.Fx_r_cmd_N = 4500.0 * ones(M, 1);
sim.Fx_r_applied_N = 4500.0 * ones(M, 1);
sim.Fx_r_eff_N = 4500.0 * ones(M, 1);
sim.alpha_f = 0.12 * ones(M, 1);
sim.alpha_r = 0.35 * ones(M, 1);
sim.Fy_f = 5000.0 * ones(M, 1);
sim.Fy_r = 4800.0 * ones(M, 1);
sim.Fy_r_cap = 7500.0 * ones(M, 1);
sim.mu_scale = ones(M, 1);
sim.alpha_f_out_of_domain = false(M, 1);
sim.alpha_r_out_of_domain = true(M, 1);
sim.sat_delta_amp = false(M, 1);
sim.sat_delta_rate = false(M, 1);
sim.sat_Fx_amp = false(M, 1);
sim.sat_Fx_rate = false(M, 1);
sim.solver_status = zeros(M, 1);
sim.fallback_used = false(M, 1);
sim.step_compute_ms = 0.25 * ones(M, 1);
sim.solver_backend = 'base_matlab';
sim.terminated_early = false;
sim.termination_reason = 'none';
sim.termination_time_s = NaN;
sim.disturbance_time_s = NaN;
end
