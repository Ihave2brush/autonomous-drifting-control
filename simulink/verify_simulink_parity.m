function report = verify_simulink_parity(rebuild_model)
%VERIFY_SIMULINK_PARITY Cross-verify drift_eval_harness.slx vs MATLAB RK4.
%
%   report = verify_simulink_parity()
%   report = verify_simulink_parity(rebuild_model)
%
% Replays the exact 8D open-loop input & friction sequence from
% results/exp02_plant/parity_reference_trajectory.csv inside
% simulink/drift_eval_harness.slx (fixed-step ode4, dt = 0.002 s) and
% verifies max 8D state error < 1e-6 (and tire force / diagnostic parity).
% Also verifies closed-loop parity (affine feedback + actuator rate/amp
% limits + mid-run impulse + low-mu patch) against eval/run_closed_loop_sim.m.
%
% Saves JSON verification report to:
%   results/simulink_parity/simulink_open_loop_parity.json

if nargin < 1 || isempty(rebuild_model)
    rebuild_model = false;
end

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'models'), fullfile(root, 'eval'), fullfile(root, 'simulink'));

slx_path = fullfile(root, 'simulink', 'drift_eval_harness.slx');
if rebuild_model || exist(slx_path, 'file') ~= 4
    build_drift_eval_harness(slx_path);
end

% Load frozen parameters & reference parity trajectory CSV
params = load_vehicle_params(fullfile(root, 'config', 'vehicle_params.json'));
proto  = jsondecode(fileread(fullfile(root, 'config', 'test_protocol.json')));
ref_csv = fullfile(root, 'results', 'exp02_plant', 'parity_reference_trajectory.csv');
assert(exist(ref_csv, 'file') == 2, 'verify_simulink_parity:MissingRefCSV', ...
    'Parity reference CSV not found: %s', ref_csv);

tbl = readtable(ref_csv);
t_ref = double(tbl.t_s);
dt_sim = double(proto.simulation.dt_sim);
Ts_ctrl = double(proto.simulation.Ts_ctrl);
substeps = round(Ts_ctrl / dt_sim);
R_star = double(proto.skidpad.R_star);
T_par = t_ref(end);

% Extract exact 50 Hz ZOH open-loop inputs (rows 1, 11, 21, ..., 2491)
idx_50 = 1:substeps:(numel(t_ref) - 1);
u_open_loop_data = [t_ref(idx_50), double(tbl.delta_rad(idx_50)), double(tbl.Fx_r_cmd_N(idx_50))];
mu_scale_data = [t_ref(1:end-1), double(tbl.mu_scale(1:end-1))];

x0_8d = [ ...
    double(tbl.vx_m_s(1)); ...
    double(tbl.vy_m_s(1)); ...
    double(tbl.r_rad_s(1)); ...
    double(tbl.X_m(1)); ...
    double(tbl.Y_m(1)); ...
    double(tbl.psi_rad(1)); ...
    double(tbl.e_r_m(1)); ...
    double(tbl.e_chi_rad(1))];

p_vec = pack_p_vec(params, R_star);

% Load model & run open-loop parity replay in Simulink (ode4, dt=0.002 s)
[~, mdl_name, ~] = fileparts(slx_path);
load_system(slx_path);
c_mdl = onCleanup(@() close_system(mdl_name, 0));

simIn = Simulink.SimulationInput(mdl_name);
simIn = set_mws_vars(simIn, mdl_name, { ...
    'dt_sim', dt_sim; ...
    'Ts_ctrl', Ts_ctrl; ...
    'T_sim', T_par; ...
    'p_vec', p_vec; ...
    'x0_8d', x0_8d; ...
    'u_init', u_open_loop_data(1, 2:3).'; ...
    'u_open_loop_data', u_open_loop_data; ...
    'mu_scale_data', mu_scale_data; ...
    'ctrl_mode', 0.0; ...
    'enable_actuator_limits', 0.0; ...
    'impulse_cfg', [0.0; 5.0; 0.0; 0.0]});

simOut = sim(simIn);

x_sl_ts = get_yout_ts(simOut.yout, 'x_8d', 1);
d_sl_ts = get_yout_ts(simOut.yout, 'diag_vec', 5);

t_sl = double(x_sl_ts.Time(:));
x_sl = squeeze_to_2d(double(x_sl_ts.Data), numel(t_sl), 8);
d_sl = squeeze_to_2d(double(d_sl_ts.Data), numel(t_sl), 9);

assert(numel(t_sl) == numel(t_ref), 'verify_simulink_parity:LengthMismatch', ...
    'Time vector length mismatch: Simulink=%d vs Ref=%d.', numel(t_sl), numel(t_ref));
max_time_diff = max(abs(t_sl - t_ref));

X_ref = [ ...
    double(tbl.vx_m_s), double(tbl.vy_m_s), double(tbl.r_rad_s), ...
    double(tbl.X_m), double(tbl.Y_m), double(tbl.psi_rad), ...
    double(tbl.e_r_m), double(tbl.e_chi_rad)];

state_names = {'vx_m_s', 'vy_m_s', 'r_rad_s', 'X_m', 'Y_m', 'psi_rad', 'e_r_m', 'e_chi_rad'};
state_diff = abs(x_sl - X_ref);
max_err_per_state = max(state_diff, [], 1);
rms_err_per_state = sqrt(mean(state_diff.^2, 1));
max_8d_err = max(max_err_per_state);

% Diagnostic force & slip angle parity (rows 1..N, where inputs match exactly;
% at final row N+1, From Workspace holds row N input just like simulate_open_loop)
D_ref = [ ...
    double(tbl.alpha_f_rad), double(tbl.alpha_r_rad), ...
    double(tbl.Fy_f_N), double(tbl.Fy_r_N), ...
    double(tbl.Fy_r_cap_N), double(tbl.Fx_r_eff_N)];
diag_names = {'alpha_f_rad', 'alpha_r_rad', 'Fy_f_N', 'Fy_r_N', 'Fy_r_cap_N', 'Fx_r_eff_N'};
diag_diff = abs(d_sl(:, 1:6) - D_ref);
max_diag_err = max(diag_diff, [], 1);

tol = double(proto.experiments.exp03_equilibrium.simulink_parity_tol); % 1e-6
open_loop_passed = (max_8d_err < tol) && (max_time_diff < 1e-12);

% -------------------------------------------------------------------------
% Closed-Loop Cross-Check: affine feedback + actuator limits + impulse + mu drop
% -------------------------------------------------------------------------
T_cl = 3.0;
N_cl_sub = round(T_cl / dt_sim);
t_500_cl = (0:(N_cl_sub - 1))' * dt_sim;
mu_cl_vec = ones(N_cl_sub, 1);
mu_cl_vec(t_500_cl >= 1.2 - 1e-12 & t_500_cl < 1.8 - 1e-12) = 0.70;

x5_star_cl = [11.0; -2.0; 0.48; 0.0; 0.0];
u_star_cl  = [-0.15; 4200.0];
K_lqr_cl   = [ ...
    0.02, -0.18, 0.35, -0.04, 0.25; ...
    -450.0, 220.0, -600.0, 180.0, -300.0];
x0_cl_5d = [11.5; -1.4; 0.40; 1.2; 0.05];
pose0_cl = polar_error_kinematics('polar_to_global', x0_cl_5d(4:5), x0_cl_5d(1:3), R_star, 0.0);
x0_cl_8d = [x0_cl_5d(1:3); pose0_cl; x0_cl_5d(4:5)];
u_init_cl = u_star_cl;
imp_t = 1.0;
imp_db = deg2rad(-8.0);
imp_dr = 0.30;

% Run in MATLAB run_closed_loop_sim
ctrl_lqr_fn = @(x5, u_p, t_k, cs) lqr_test_ctrl(x5, x5_star_cl, u_star_cl, K_lqr_cl, cs);
opts_cl = struct( ...
    'dt_sim', dt_sim, ...
    'Ts_ctrl', Ts_ctrl, ...
    'T_sim', T_cl, ...
    'R_star', R_star, ...
    'u_init', u_init_cl, ...
    'mu_patch', struct('t_start_s', 1.2, 't_end_s', 1.8, 'mu_scale_drop', 0.70, 'mu_scale_nominal', 1.0), ...
    'impulse', struct('t_s', imp_t, 'd_beta_rad', imp_db, 'd_r_rad_s', imp_dr), ...
    'enforce_termination', false, ...
    'apply_limits', true);
sim_ml = run_closed_loop_sim(x0_cl_8d, ctrl_lqr_fn, struct(), params, opts_cl);

% Run identical scenario in Simulink drift_eval_harness.slx
simIn_cl = Simulink.SimulationInput(mdl_name);
simIn_cl = set_mws_vars(simIn_cl, mdl_name, { ...
    'dt_sim', dt_sim; ...
    'Ts_ctrl', Ts_ctrl; ...
    'T_sim', T_cl; ...
    'p_vec', p_vec; ...
    'x0_8d', x0_cl_8d; ...
    'u_init', u_init_cl; ...
    'u_open_loop_data', [0.0, 0.0, 0.0; T_cl, 0.0, 0.0]; ...
    'mu_scale_data', [t_500_cl, mu_cl_vec]; ...
    'ctrl_mode', 1.0; ...
    'enable_actuator_limits', 1.0; ...
    'x5_star', x5_star_cl; ...
    'u_star', u_star_cl; ...
    'K_lqr', K_lqr_cl; ...
    'impulse_cfg', [1.0; imp_t; imp_db; imp_dr]});

simOut_cl = sim(simIn_cl);
x_cl_sl_ts = get_yout_ts(simOut_cl.yout, 'x_8d', 1);
u_cl_sl_ts = get_yout_ts(simOut_cl.yout, 'u_applied', 2);
s_cl_sl_ts = get_yout_ts(simOut_cl.yout, 'sat_flags', 4);

t_cl_sl = double(x_cl_sl_ts.Time(:));
x_cl_sl = squeeze_to_2d(double(x_cl_sl_ts.Data), numel(t_cl_sl), 8);
u_cl_sl = squeeze_to_2d(double(u_cl_sl_ts.Data), numel(double(u_cl_sl_ts.Time(:))), 2);
s_cl_sl = squeeze_to_2d(double(s_cl_sl_ts.Data), numel(double(s_cl_sl_ts.Time(:))), 4);

x_cl_sl_50 = sample_at_times(t_cl_sl, x_cl_sl, sim_ml.t);
% Compare wrapped e_chi
cl_diff = abs(x_cl_sl_50 - sim_ml.x);
cl_diff(:, 8) = abs(polar_error_kinematics('wrap_angle', x_cl_sl_50(:, 8) - sim_ml.x(:, 8)));
cl_max_8d_err = max(cl_diff, [], 'all');

% Compare applied controls and saturation flags at the 150 executed 50 Hz steps
n_cl_ctrl = sim_ml.n_ctrl_exec;
u_cl_sl_50 = sample_at_times(double(u_cl_sl_ts.Time(:)), u_cl_sl, sim_ml.t(1:n_cl_ctrl));
s_cl_sl_50 = sample_at_times(double(s_cl_sl_ts.Time(:)), s_cl_sl, sim_ml.t(1:n_cl_ctrl));
u_ml_50 = [sim_ml.delta_applied_rad(1:n_cl_ctrl), sim_ml.Fx_r_applied_N(1:n_cl_ctrl)];
s_ml_50 = double([sim_ml.sat_delta_amp(1:n_cl_ctrl), sim_ml.sat_delta_rate(1:n_cl_ctrl), ...
                  sim_ml.sat_Fx_amp(1:n_cl_ctrl), sim_ml.sat_Fx_rate(1:n_cl_ctrl)]);

cl_u_max_err = max(abs(u_cl_sl_50 - u_ml_50), [], 'all');
cl_sat_mismatch_count = sum(any(abs(s_cl_sl_50 - s_ml_50) > 0.5, 2));
closed_loop_passed = (cl_max_8d_err < tol) && (cl_u_max_err < 1e-10) && (cl_sat_mismatch_count == 0);

% Build structured report
per_state_struct = struct();
for i = 1:numel(state_names)
    per_state_struct.(state_names{i}) = struct( ...
        'max_abs_err', max_err_per_state(i), ...
        'rms_err', rms_err_per_state(i));
end
per_diag_struct = struct();
for i = 1:numel(diag_names)
    per_diag_struct.(diag_names{i}) = max_diag_err(i);
end

report = struct();
report.schema_version = '1.0';
report.generated_utc = char(datetime('now', 'TimeZone', 'UTC', ...
    'Format', 'yyyy-MM-dd''T''HH:mm:ss''Z'''));
report.matlab_version = version;
report.vehicle_params_version = char(params.version);
report.test_protocol_version = char(proto.version);
report.simulink_model = 'simulink/drift_eval_harness.slx';
report.reference_csv = 'results/exp02_plant/parity_reference_trajectory.csv';
report.solver = 'ode4 (fixed-step RK4)';
report.dt_sim_s = dt_sim;
report.Ts_ctrl_s = Ts_ctrl;
report.tolerance = tol;
report.open_loop_parity = struct( ...
    'passed', logical(open_loop_passed), ...
    'num_samples', numel(t_ref), ...
    'T_s', T_par, ...
    'max_time_diff_s', max_time_diff, ...
    'max_8d_state_err', max_8d_err, ...
    'per_state', per_state_struct, ...
    'per_diagnostic_max_err', per_diag_struct);
report.closed_loop_parity = struct( ...
    'passed', logical(closed_loop_passed), ...
    'description', 'Affine 5D feedback + actuator rate/amp limits + mid-run impulse (t=1.0s) + low-mu patch ([1.2,1.8]s, mu=0.70)', ...
    'T_s', T_cl, ...
    'num_ctrl_steps', n_cl_ctrl, ...
    'max_8d_state_err', cl_max_8d_err, ...
    'max_u_applied_err', cl_u_max_err, ...
    'sat_flag_mismatch_steps', cl_sat_mismatch_count);
report.overall_passed = logical(open_loop_passed && closed_loop_passed);

% Save JSON report
out_dir = fullfile(root, 'results', 'simulink_parity');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end
json_path = fullfile(out_dir, 'simulink_open_loop_parity.json');
fid = fopen(json_path, 'w');
assert(fid > 0, 'verify_simulink_parity:OpenFailed', 'Cannot write: %s', json_path);
c_json = onCleanup(@() fclose(fid));
fwrite(fid, jsonencode(report, 'PrettyPrint', true), 'char');
clear c_json;

fprintf('\n=== Simulink vs MATLAB RK4 Parity Verification ===\n');
fprintf('  Open-loop 8D max state error  : %.3e  (tol < %.1e) [%s]\n', ...
    max_8d_err, tol, pass_str(open_loop_passed));
fprintf('  Closed-loop 8D max state error: %.3e  (tol < %.1e) [%s]\n', ...
    cl_max_8d_err, tol, pass_str(closed_loop_passed));
fprintf('  Closed-loop u_applied max err : %.3e, sat mismatches: %d\n', ...
    cl_u_max_err, cl_sat_mismatch_count);
fprintf('  Saved report: %s\n', json_path);

clear c_mdl;
end

function p_vec = pack_p_vec(params, R_star)
p_vec = [ ...
    params.m; ...
    params.Iz; ...
    params.lf; ...
    params.lr; ...
    params.Fz_f; ...
    params.Fz_r; ...
    params.front.B; ...
    params.front.C; ...
    params.front.mu_nom; ...
    params.front.E; ...
    params.rear.B; ...
    params.rear.C; ...
    params.rear.mu_nom; ...
    params.rear.E; ...
    params.epsilon_F_ratio; ...
    params.alpha_official_max_rad; ...
    params.delta_min; ...
    params.delta_max; ...
    params.delta_rate_max; ...
    params.Fx_r_min; ...
    params.Fx_r_max_nominal; ...
    params.Fx_r_rate_max; ...
    R_star];
end

function [u_cmd, ctrl_state, info] = lqr_test_ctrl(x5, x5_star, u_star, K, ctrl_state)
dx5 = x5 - x5_star;
dx5(5) = polar_error_kinematics('wrap_angle', dx5(5));
u_cmd = u_star - K * dx5;
info = struct('status', 0, 'iterations', 1, 'solver_backend', 'base_matlab', 'fallback_used', false);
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

function simIn = set_mws_vars(simIn, mdl_name, pairs)
for i = 1:size(pairs, 1)
    simIn = simIn.setVariable(pairs{i, 1}, pairs{i, 2}, 'Workspace', mdl_name);
end
end

function Y = sample_at_times(t_src, X_src, t_q)
n_q = numel(t_q);
Y = zeros(n_q, size(X_src, 2));
for i = 1:n_q
    % Take last matching index in case an external reset logs pre/post at the same timestamp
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

function s = pass_str(flag)
if flag
    s = 'PASS';
else
    s = 'FAIL';
end
end
