function summary = run_exp02()
%RUN_EXP02 Execute Experiment 2 (3-DOF open-loop nonlinear dynamics validation)
% and generate the rich 8D open-loop parity reference trajectory for
% Simulink (P2.4) and PyTorch (P2.5) cross-verification.
%
% Reads frozen v1.0 config/vehicle_params.json and config/test_protocol.json.
% Outputs JSON, MAT, and CSV evidence to results/exp02_plant/.

root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(root, 'models'));

params = load_vehicle_params(fullfile(root, 'config', 'vehicle_params.json'));
proto = jsondecode(fileread(fullfile(root, 'config', 'test_protocol.json')));

out_dir = fullfile(root, 'results', 'exp02_plant');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

exp2 = proto.experiments.exp02_plant;
dt = double(proto.simulation.dt_sim);
T_exp2 = double(exp2.T_sim_s);
V0 = double(exp2.V0_m_s);
delta_deg = double(exp2.delta_deg);
delta_rad = deg2rad(delta_deg);
ratios = double(exp2.Fx_r_mu_fz_ratios(:))';
mu_scale = double(exp2.mu_scale);
R_star = double(proto.skidpad.R_star);

q_r_nom = params.rear.mu_nom * params.Fz_r; % = 2 * D_wr = 9198.4766 N

% Initial 6D state for open-loop origin-referenced step sweep
x0_6d = [V0; 0.0; 0.0; 0.0; 0.0; 0.0];

opts_6d = struct('dt', dt, 'T', T_exp2, 'mu_scale', mu_scale, ...
    'R_star', R_star, 'zoh_per_step', true, 'enable_termination', false);

num_cases = numel(ratios);
cases_summary = [];
cases_sim = cell(num_cases, 1);

fprintf('\n=== Experiment 2: Open-Loop 3-DOF Nonlinear Vehicle Validation ===\n');
fprintf('V0 = %.1f m/s, delta = %+.1f deg, T = %.1f s, dt = %.4f s, mu_nom_r*Fz_r = %.2f N\n', ...
    V0, delta_deg, T_exp2, dt, q_r_nom);
fprintf('%-8s | %-9s | %-10s | %-10s | %-9s | %-9s | %-10s | %-s\n', ...
    'Fx/muFz', 'Fx_r [N]', 'Fy_rcap[N]', 'Peak|b|[d]', 'Peak r', 'Min vx', 'a_r_out%', 'Classification');
fprintf('%s\n', repmat('-', 1, 96));

for k = 1:num_cases
    ratio = ratios(k);
    Fx_r = ratio * q_r_nom;
    u_const = [delta_rad; Fx_r];

    sim = simulate_open_loop(x0_6d, u_const, params, opts_6d);
    cases_sim{k} = sim;

    peak_abs_beta_deg = max(abs(sim.beta_deg));
    [peak_abs_r, idx_r] = max(abs(sim.r));
    peak_r_signed = sim.r(idx_r);
    min_vx = min(sim.vx);
    max_V = max(sim.V);
    Fy_r_cap = sim.Fy_r_cap(1);

    % Dynamic regime classification (transparent physical thresholds)
    idx_30 = find(abs(sim.beta_deg) >= 30.0, 1);
    idx_70 = find(abs(sim.beta_deg) >= 70.0, 1);
    t_30 = NaN; if ~isempty(idx_30), t_30 = sim.t(idx_30); end
    t_70 = NaN; if ~isempty(idx_70), t_70 = sim.t(idx_70); end

    if peak_abs_beta_deg >= 45.0 || min_vx < 2.0
        if isfinite(t_70) && t_70 > 2.5
            regime = 'Delayed Power Oversteer -> Spin-out';
        elseif isfinite(t_70) && t_70 > 1.3
            regime = 'Rapid Power Oversteer -> Spin-out';
        else
            regime = 'Immediate Violent Spin-out';
        end
    elseif peak_abs_beta_deg >= 15.0
        regime = 'Power Oversteer / Large Sideslip';
    else
        regime = 'Stable Cornering';
    end

    c = struct();
    c.case_id = sprintf('exp02_fx_%02d', round(ratio * 100));
    c.Fx_r_ratio = ratio;
    c.Fx_r_N = Fx_r;
    c.delta_deg = delta_deg;
    c.Fy_r_cap_N = Fy_r_cap;
    c.peak_abs_beta_deg = peak_abs_beta_deg;
    c.final_beta_deg = sim.beta_deg(end);
    c.t_beta_30deg_s = t_30;
    c.t_beta_70deg_s = t_70;
    c.peak_r_rad_s = peak_r_signed;
    c.peak_abs_r_rad_s = peak_abs_r;
    c.final_r_rad_s = sim.r(end);
    c.min_vx_m_s = min_vx;
    c.final_vx_m_s = sim.vx(end);
    c.max_V_m_s = max_V;
    c.final_V_m_s = sim.V(end);
    c.alpha_f_max_abs_deg = sim.alpha_f_max_abs_deg;
    c.alpha_r_max_abs_deg = sim.alpha_r_max_abs_deg;
    c.alpha_f_extrap_ratio = sim.alpha_f_extrap_ratio;
    c.alpha_r_extrap_ratio = sim.alpha_r_extrap_ratio;
    c.classification = regime;
    if k == 1
        cases_summary = repmat(c, num_cases, 1);
    else
        cases_summary(k) = c;
    end

    fprintf('%-8.2f | %-9.2f | %-10.2f | %-10.2f | %-9.3f | %-9.2f | %-10.2f | %s\n', ...
        ratio, Fx_r, Fy_r_cap, peak_abs_beta_deg, peak_r_signed, min_vx, ...
        100 * sim.alpha_r_extrap_ratio, regime);

    % Save 50 Hz CSV trajectory for plotting / inspection
    stride = round(proto.simulation.Ts_ctrl / dt);
    idx_50 = 1:stride:numel(sim.t);
    csv_path = fullfile(out_dir, sprintf('%s.csv', c.case_id));
    write_exp2_csv(csv_path, sim, idx_50);
end

% -------------------------------------------------------------------------
% Rich multi-input 8D open-loop excitation trajectory for P2.4 Simulink &
% P2.5 PyTorch numerical parity verification.
% Exercises:
%   - Positive & negative steering (including countersteer)
%   - Varying Fx_r including high drive force
%   - Mid-run mu_scale = 0.70 segment triggering plant Fx_r_eff saturation
%   - Large slip angles exceeding +/-18.56 deg official domain
%   - Coupled 8D [vx, vy, r, X, Y, psi, e_r, e_chi] integration around R*=25 m
% -------------------------------------------------------------------------
T_par = 5.0;
Ts_ctrl = double(proto.simulation.Ts_ctrl);
substeps = round(Ts_ctrl / dt);
N_par = round(T_par / dt);
N_ctrl = round(T_par / Ts_ctrl);
assert(N_par == N_ctrl * substeps, 'Parity horizon mismatch.');

% Initial 8D state on skidpad with nontrivial drift attitude & radial offset
vx0_p = 11.5;
vy0_p = -1.8;
r0_p  = 0.42;
er0_p = 1.2;
echi0_p = 0.06;
theta0_p = 0.0;
pose0_p = polar_error_kinematics('polar_to_global', [er0_p; echi0_p], ...
    [vx0_p; vy0_p; r0_p], R_star, theta0_p, [0.0; 0.0]);
x0_8d = [vx0_p; vy0_p; r0_p; pose0_p; er0_p; echi0_p];

% Build deterministic 50 Hz ZOH open-loop excitation inputs expanded to
% 500 Hz per-step arrays. A simple deterministic catch rule shapes the
% precomputed open-loop input table so the 5.0 s maneuver stays strictly in
% the forward driving/drifting domain (vx > 8 m/s) while exercising:
%   - Positive steering + high rear drive initiating CCW oversteer (|alpha_r| > 18.56 deg)
%   - Real countersteering (delta < 0) catching the slide cleanly
%   - Mid-run mu_scale = 0.70 segment where Fx_r_cmd = 7200 N > mu_r*Fz_r = 6438.9 N
%     actively triggers plant Fx_r_eff saturation and the smooth 0.05 friction floor
%   - Coupled 8D [vx, vy, r, X, Y, psi, e_r, e_chi] kinematics around R* = 25 m
u_par = zeros(N_par, 2);
mu_par = ones(N_par, 1);
x_gen = x0_8d;
for j = 1:N_ctrl
    tj = (j - 1) * Ts_ctrl;
    beta_j = atan2(x_gen(2), x_gen(1));
    r_j = x_gen(3);
    if tj < 0.45
        % Phase 1: Initiate CCW power oversteer into large rear slip (> 18.56 deg)
        delta_j = deg2rad(6.0);
        Fx_j = 6800.0;
        mu_j = 1.0;
    elseif tj < 2.20
        % Phase 2: Countersteer catch & smooth forward recovery
        delta_j = max(min(1.25 * beta_j - 0.45 * r_j, deg2rad(25.0)), deg2rad(-30.0));
        Fx_j = 1200.0 + 800.0 * sin(2 * pi * 0.5 * (tj - 0.45));
        mu_j = 1.0;
    elseif tj < 2.80
        % Phase 3: Low-mu patch (mu_scale = 0.70) with Fx_r_cmd > mu_r*Fz_r
        % to actively exercise plant Fx_r_eff saturation & smooth friction floor
        delta_j = max(min(1.20 * beta_j - 0.40 * r_j, deg2rad(20.0)), deg2rad(-20.0));
        Fx_j = 7200.0;
        mu_j = 0.70;
    else
        % Phase 4: Nominal-mu gentle cornering & weave
        delta_j = max(min(1.0 * beta_j - 0.25 * r_j + deg2rad(3.5 * sin(2 * pi * 0.45 * (tj - 2.80))), ...
            deg2rad(20.0)), deg2rad(-20.0));
        Fx_j = 1400.0 + 700.0 * cos(2 * pi * 0.5 * (tj - 2.80));
        mu_j = 1.0;
    end
    rows = ((j - 1) * substeps + 1):(j * substeps);
    u_par(rows, 1) = delta_j;
    u_par(rows, 2) = Fx_j;
    mu_par(rows) = mu_j;
    % Advance generator state identically with RK4 over substeps
    uk = [delta_j; Fx_j];
    for s_idx = 1:substeps
        rhs_g = @(xs) [vehicle_dynamics(xs(1:3), uk, params, mu_j); ...
                       vehicle_kinematics(xs(4:6), xs(1:3)); ...
                       polar_error_kinematics(xs(7:8), xs(1:3), vehicle_dynamics(xs(1:3), uk, params, mu_j), R_star)];
        x_gen = rk4_step(rhs_g, x_gen, dt);
    end
end

opts_par = struct('dt', dt, 'T', T_par, 'mu_scale', mu_par, ...
    'R_star', R_star, 'zoh_per_step', true, 'enable_termination', false);
sim_parity = simulate_open_loop(x0_8d, u_par, params, opts_par);

% Verify step-size convergence on the same continuous-step ZOH excitation:
% compare dt = 0.002 s vs dt = 0.0005 s (4x finer, exact same ZOH inputs!)
u_par_fine = repelem(u_par, 4, 1);
mu_par_fine = repelem(mu_par, 4, 1);
opts_par_fine = struct('dt', dt / 4.0, 'T', T_par, 'mu_scale', mu_par_fine, ...
    'R_star', R_star, 'zoh_per_step', true, 'enable_termination', false);
sim_parity_fine = simulate_open_loop(x0_8d, u_par_fine, params, opts_par_fine);

diff_conv = abs(sim_parity.x - sim_parity_fine.x(1:4:end, :));
conv_max_per_state = max(diff_conv, [], 1);
conv_max_overall = max(conv_max_per_state);

fprintf('\n=== 8D Multi-Input Parity Trajectory & Numerical Checks ===\n');
fprintf('Parity trajectory: T=%.1f s, dt=%.4f s, N=%d steps\n', T_par, dt, N_par);
fprintf('  State ranges: vx=[%.2f, %.2f], beta=[%.2f, %.2f] deg, r=[%.3f, %.3f] rad/s\n', ...
    min(sim_parity.vx), max(sim_parity.vx), min(sim_parity.beta_deg), max(sim_parity.beta_deg), ...
    min(sim_parity.r), max(sim_parity.r));
fprintf('  Plant Fx_r saturation active samples: %d / %d\n', ...
    sum(sim_parity.u(:, 2) > sim_parity.Fx_r_eff + 1e-9), numel(sim_parity.t));
fprintf('  Out-of-domain alpha ratios: front=%.2f%%, rear=%.2f%%\n', ...
    100 * sim_parity.alpha_f_extrap_ratio, 100 * sim_parity.alpha_r_extrap_ratio);
fprintf('  Polar ODE vs Global max diff: |e_r|=%.3e m, |e_chi|=%.3e rad\n', ...
    sim_parity.polar_er_max_diff, sim_parity.polar_echi_max_diff);
fprintf('  Step convergence (dt=0.002 vs 0.0005): max state err = %.3e (tol < 1e-4)\n', ...
    conv_max_overall);

assert(sim_parity.polar_er_max_diff < 1e-6, 'Polar e_r ODE vs global mismatch.');
assert(sim_parity.polar_echi_max_diff < 1e-6, 'Polar e_chi ODE vs global mismatch.');
assert(conv_max_overall < 1e-4, 'RK4 step-size convergence exceeded 1e-4.');

% Write parity trajectory CSV (full 500 Hz) for PyTorch / Simulink parity
parity_csv = fullfile(out_dir, 'parity_reference_trajectory.csv');
write_parity_csv(parity_csv, sim_parity);

% Save JSON summary
summary = struct();
summary.schema_version = '1.0';
summary.generated_utc = char(datetime('now', 'TimeZone', 'UTC', 'Format', 'yyyy-MM-dd''T''HH:mm:ss''Z'''));
summary.matlab_version = version;
summary.vehicle_params_version = params.version;
summary.test_protocol_version = proto.version;
summary.nominal_conditions = struct( ...
    'V0_m_s', V0, ...
    'delta_deg', delta_deg, ...
    'T_sim_s', T_exp2, ...
    'dt_sim_s', dt, ...
    'mu_scale', mu_scale, ...
    'mu_nom_r_Fz_r_N', q_r_nom);
summary.exp02_cases = cases_summary;
summary.parity_reference = struct( ...
    'csv_file', 'parity_reference_trajectory.csv', ...
    'T_s', T_par, ...
    'dt_s', dt, ...
    'Ts_ctrl_s', Ts_ctrl, ...
    'substeps', substeps, ...
    'R_star_m', R_star, ...
    'x0_8d', x0_8d.', ...
    'min_vx_m_s', min(sim_parity.vx), ...
    'max_abs_beta_deg', max(abs(sim_parity.beta_deg)), ...
    'plant_Fx_sat_count', sum(sim_parity.u(:, 2) > sim_parity.Fx_r_eff + 1e-9), ...
    'alpha_f_extrap_ratio', sim_parity.alpha_f_extrap_ratio, ...
    'alpha_r_extrap_ratio', sim_parity.alpha_r_extrap_ratio, ...
    'polar_er_max_diff_m', sim_parity.polar_er_max_diff, ...
    'polar_echi_max_diff_rad', sim_parity.polar_echi_max_diff, ...
    'step_convergence_dt_coarse_s', dt, ...
    'step_convergence_dt_fine_s', dt / 4.0, ...
    'step_convergence_max_err_per_state', conv_max_per_state, ...
    'step_convergence_max_err_overall', conv_max_overall);

json_path = fullfile(out_dir, 'exp02_summary.json');
fid = fopen(json_path, 'w');
assert(fid > 0, 'Cannot open exp02_summary.json for writing.');
c_json = onCleanup(@() fclose(fid));
fwrite(fid, jsonencode(summary, 'PrettyPrint', true), 'char');
clear c_json;

mat_path = fullfile(out_dir, 'exp02_trajectories.mat');
save(mat_path, 'summary', 'cases_sim', 'sim_parity', 'u_par', 'mu_par', 'x0_8d', 'params');

fprintf('Saved:\n  %s\n  %s\n  %s\n', json_path, mat_path, parity_csv);
end

function write_exp2_csv(csv_path, sim, idx)
fid = fopen(csv_path, 'w');
assert(fid > 0, 'Cannot open CSV for writing: %s', csv_path);
c = onCleanup(@() fclose(fid));
fprintf(fid, 't_s,vx_m_s,vy_m_s,r_rad_s,V_m_s,beta_deg,X_m,Y_m,psi_rad,delta_rad,Fx_r_cmd_N,Fx_r_eff_N,alpha_f_deg,alpha_r_deg,Fy_f_N,Fy_r_N,Fy_r_cap_N,alpha_f_out,alpha_r_out\n');
for i = idx
    fprintf(fid, '%.6f,%.10f,%.10f,%.10f,%.10f,%.10f,%.10f,%.10f,%.10f,%.10f,%.6f,%.6f,%.10f,%.10f,%.6f,%.6f,%.6f,%d,%d\n', ...
        sim.t(i), sim.vx(i), sim.vy(i), sim.r(i), sim.V(i), sim.beta_deg(i), ...
        sim.X(i), sim.Y(i), sim.psi(i), sim.u(i, 1), sim.u(i, 2), sim.Fx_r_eff(i), ...
        sim.alpha_f_deg(i), sim.alpha_r_deg(i), sim.Fy_f(i), sim.Fy_r(i), ...
        sim.Fy_r_cap(i), sim.alpha_f_out_of_domain(i), sim.alpha_r_out_of_domain(i));
end
end

function write_parity_csv(csv_path, sim)
fid = fopen(csv_path, 'w');
assert(fid > 0, 'Cannot open parity CSV for writing: %s', csv_path);
c = onCleanup(@() fclose(fid));
fprintf(fid, 't_s,delta_rad,Fx_r_cmd_N,mu_scale,vx_m_s,vy_m_s,r_rad_s,X_m,Y_m,psi_rad,e_r_m,e_chi_rad,alpha_f_rad,alpha_r_rad,Fy_f_N,Fy_r_N,Fy_r_cap_N,Fx_r_eff_N\n');
for i = 1:numel(sim.t)
    fprintf(fid, '%.6f,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g\n', ...
        sim.t(i), sim.u(i, 1), sim.u(i, 2), sim.mu_scale(i), ...
        sim.vx(i), sim.vy(i), sim.r(i), sim.X(i), sim.Y(i), sim.psi(i), ...
        sim.e_r_ode(i), sim.e_chi_ode(i), sim.alpha_f(i), sim.alpha_r(i), ...
        sim.Fy_f(i), sim.Fy_r(i), sim.Fy_r_cap(i), sim.Fx_r_eff(i));
end
end
