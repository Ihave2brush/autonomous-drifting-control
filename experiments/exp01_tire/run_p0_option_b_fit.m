function summary = run_p0_option_b_fit()
%RUN_P0_OPTION_B_FIT Fit Option B front/rear single-wheel Pacejka models
% and evaluate 0-40 deg analytical extension for S1 sign-off and P0 freeze.
%
% Uses the existing S1 fit_official_lateral.m without modifying any S1
% files. Saves JSON and MAT evidence to results/p0_option_b_fit/.

root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(root, 'config'), ...
        fullfile(root, 'models'), ...
        fullfile(root, 'experiments', 'exp01_tire'));

out_dir = fullfile(root, 'results', 'p0_option_b_fit');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

% Vehicle baseline: D-segment RWD sedan (50.9/49.1 weight distribution)
veh.m = 1750.0;      % kg
veh.Iz = 2875.0;     % kg*m^2
veh.g = 9.81;        % m/s^2
veh.lf = 1.400;      % m
veh.lr = 1.450;      % m
veh.L = 2.850;       % m (exact lf + lr)
assert(abs(veh.L - (veh.lf + veh.lr)) < 1e-12, 'Wheelbase mismatch.');

veh.Fz_f = veh.m * veh.g * veh.lr / veh.L; % 8734.342105263158 N
veh.Fz_r = veh.m * veh.g * veh.lf / veh.L; % 8433.157894736842 N
veh.Fz_fw = 0.5 * veh.Fz_f;                % 4367.171052631579 N
veh.Fz_rw = 0.5 * veh.Fz_r;                % 4216.578947368421 N

% Identical S1 MF52 operating settings (except exact single-wheel Fz)
p_s1 = tire_parameters();
base_settings = struct( ...
    'model_name', p_s1.model_name, ...
    'model_type', p_s1.model_type, ...
    'Vx', 27.78, ...
    'gamma', 0.0, ...
    'pressure_pa', 262000.0, ...
    'alpha_max', 0.3239, ...
    'fit_intervals', 800, ...
    'derivative_step', 1e-6);

% 1. S1 baseline reference check (4300 N)
s1_settings = base_settings;
s1_settings.Fz = p_s1.Fz;
[coeff_s1_refit, ref_s1, fit_s1] = fit_official_lateral(s1_settings);

% 2. Option B Front single wheel (Fz_fw = 4367.171052631579 N)
front_settings = base_settings;
front_settings.Fz = veh.Fz_fw;
[coeff_f, ref_f, fit_f] = fit_official_lateral(front_settings);

% 3. Option B Rear single wheel (Fz_rw = 4216.578947368421 N)
rear_settings = base_settings;
rear_settings.Fz = veh.Fz_rw;
[coeff_r, ref_r, fit_r] = fit_official_lateral(rear_settings);

% Analyze 0-40 deg curves and post-peak slope behavior for all 3 sets
alpha_ext_deg = linspace(0, 40, 4001)';
alpha_ext_rad = deg2rad(alpha_ext_deg);

s1_entry = build_tire_summary('s1_baseline_4300N', p_s1.Fz, ...
    struct('B', p_s1.B, 'C', p_s1.C, 'D', p_s1.D, 'E', p_s1.E), ...
    ref_s1, fit_s1, base_settings.alpha_max, alpha_ext_rad, alpha_ext_deg);
s1_entry.refit_max_coeff_diff = max([ ...
    abs(coeff_s1_refit.B - p_s1.B), ...
    abs(coeff_s1_refit.C - p_s1.C), ...
    abs(coeff_s1_refit.D - p_s1.D), ...
    abs(coeff_s1_refit.E - p_s1.E)]);

front_entry = build_tire_summary('option_b_front_single_wheel', veh.Fz_fw, ...
    coeff_f, ref_f, fit_f, base_settings.alpha_max, alpha_ext_rad, alpha_ext_deg);

rear_entry = build_tire_summary('option_b_rear_single_wheel', veh.Fz_rw, ...
    coeff_r, ref_r, fit_r, base_settings.alpha_max, alpha_ext_rad, alpha_ext_deg);

% Axle-level exact envelope consistency verification (mu_scale = 1.0)
axle_check = struct();
axle_check.Fz_f = veh.Fz_f;
axle_check.Fz_r = veh.Fz_r;
axle_check.mu_nom_f = front_entry.mu_nom;
axle_check.mu_nom_r = rear_entry.mu_nom;
axle_check.D_f_axle_from_2Dw = 2.0 * coeff_f.D;
axle_check.D_f_axle_from_muFz = front_entry.mu_nom * veh.Fz_f;
axle_check.D_f_envelope_abs_diff = abs(axle_check.D_f_axle_from_2Dw - axle_check.D_f_axle_from_muFz);
axle_check.D_r_axle_from_2Dw = 2.0 * coeff_r.D;
axle_check.D_r_axle_from_muFz = rear_entry.mu_nom * veh.Fz_r;
axle_check.D_r_envelope_abs_diff = abs(axle_check.D_r_axle_from_2Dw - axle_check.D_r_axle_from_muFz);
axle_check.C_alpha_f_axle_N_rad = 2.0 * front_entry.C_alpha_N_rad;
axle_check.C_alpha_r_axle_N_rad = 2.0 * rear_entry.C_alpha_N_rad;
% Classical steady-state understeer gradient K_us = (Fz_f/C_af - Fz_r/C_ar)/g [rad/(m/s^2)]
axle_check.understeer_gradient_rad_per_mps2 = ...
    (veh.Fz_f / axle_check.C_alpha_f_axle_N_rad - veh.Fz_r / axle_check.C_alpha_r_axle_N_rad) / veh.g;
axle_check.understeer_gradient_deg_per_g = ...
    rad2deg(axle_check.understeer_gradient_rad_per_mps2 * veh.g);

assert(axle_check.D_f_envelope_abs_diff < 1e-11, 'Front axle envelope mismatch.');
assert(axle_check.D_r_envelope_abs_diff < 1e-11, 'Rear axle envelope mismatch.');

% Assemble JSON-serializable summary
summary = struct();
summary.schema_version = '1.0';
summary.generated_utc = char(datetime('now', 'TimeZone', 'UTC', 'Format', 'yyyy-MM-dd''T''HH:mm:ss''Z'''));
summary.matlab_version = version;
summary.source_model = char(p_s1.model_name);
summary.source_type = char(p_s1.model_type);
summary.source_version = char(p_s1.source_version);
summary.vehicle_loads = veh;
summary.operating_settings = struct( ...
    'Vx_m_s', base_settings.Vx, ...
    'gamma_rad', base_settings.gamma, ...
    'pressure_pa', base_settings.pressure_pa, ...
    'alpha_official_max_rad', base_settings.alpha_max, ...
    'alpha_official_max_deg', rad2deg(base_settings.alpha_max), ...
    'fit_intervals', base_settings.fit_intervals, ...
    'derivative_step_rad', base_settings.derivative_step);
summary.s1_baseline = s1_entry;
summary.option_b_front = front_entry;
summary.option_b_rear = rear_entry;
summary.axle_envelope_check = axle_check;

% Save JSON summary
json_path = fullfile(out_dir, 'option_b_fit_summary.json');
fid = fopen(json_path, 'w');
assert(fid > 0, 'Failed to open JSON file for writing.');
cleaner = onCleanup(@() fclose(fid));
fwrite(fid, jsonencode(summary, 'PrettyPrint', true), 'char');
clear cleaner;

% Save full curve data to MAT for plotting (e.g., IEEE Fig. 1) and verification
curves = struct();
curves.alpha_official_rad = ref_s1.alpha;
curves.alpha_official_deg = rad2deg(ref_s1.alpha);
curves.Fy_official_s1 = ref_s1.Fy;
curves.Fy_official_front = ref_f.Fy;
curves.Fy_official_rear = ref_r.Fy;
curves.Fy_fit_official_s1 = eval_pacejka(struct('B', p_s1.B, 'C', p_s1.C, 'D', p_s1.D, 'E', p_s1.E), ref_s1.alpha);
curves.Fy_fit_official_front = fit_f.predicted_Fy;
curves.Fy_fit_official_rear = fit_r.predicted_Fy;

curves.alpha_ext_deg = alpha_ext_deg;
curves.alpha_ext_rad = alpha_ext_rad;
curves.Fy_ext_s1 = eval_pacejka(struct('B', p_s1.B, 'C', p_s1.C, 'D', p_s1.D, 'E', p_s1.E), alpha_ext_rad);
curves.Fy_ext_front = eval_pacejka(coeff_f, alpha_ext_rad);
curves.Fy_ext_rear = eval_pacejka(coeff_r, alpha_ext_rad);
curves.dFy_ext_s1 = eval_pacejka_deriv(struct('B', p_s1.B, 'C', p_s1.C, 'D', p_s1.D, 'E', p_s1.E), alpha_ext_rad);
curves.dFy_ext_front = eval_pacejka_deriv(coeff_f, alpha_ext_rad);
curves.dFy_ext_rear = eval_pacejka_deriv(coeff_r, alpha_ext_rad);

mat_path = fullfile(out_dir, 'option_b_fit_data.mat');
save(mat_path, 'summary', 'curves', 'coeff_f', 'coeff_r', 'coeff_s1_refit', ...
    'ref_s1', 'ref_f', 'ref_r', 'fit_s1', 'fit_f', 'fit_r', 'veh');

% Print concise numerical report to stdout
fprintf('\n=== P0 Option B Tire Fit Summary ===\n');
fprintf('Front Fz_fw = %.12f N (Axle Fz_f = %.12f N)\n', veh.Fz_fw, veh.Fz_f);
fprintf('  B=%.15f, C=%.15f, D_w=%.15f N, E=%.15f\n', coeff_f.B, coeff_f.C, coeff_f.D, coeff_f.E);
fprintf('  mu_nom_f=%.15f, C_alpha_w=%.6f N/rad, alpha_peak=%.6f deg\n', ...
    front_entry.mu_nom, front_entry.C_alpha_N_rad, front_entry.alpha_peak_deg);
fprintf('  RMSE=%.4f N (val=%.4f N), MaxErr=%.4f N, SlopeRelErr=%.6f%%\n', ...
    front_entry.fit_rmse_n, front_entry.validation_rmse_n, front_entry.fit_max_err_n, ...
    100*front_entry.slope_relative_error);
fprintf('  Post-peak 0-40 deg: min_dFy=%.2f, max_dFy_postpeak=%.2f N/rad, Fy(40deg)=%.2f N (%.2f%% of D_w)\n', ...
    front_entry.ext_0_40_deg.post_peak_min_slope_N_rad, ...
    front_entry.ext_0_40_deg.post_peak_max_slope_N_rad, ...
    front_entry.ext_0_40_deg.Fy_at_40deg_N, ...
    100*front_entry.ext_0_40_deg.Fy_at_40deg_N / coeff_f.D);

fprintf('\nRear  Fz_rw = %.12f N (Axle Fz_r = %.12f N)\n', veh.Fz_rw, veh.Fz_r);
fprintf('  B=%.15f, C=%.15f, D_w=%.15f N, E=%.15f\n', coeff_r.B, coeff_r.C, coeff_r.D, coeff_r.E);
fprintf('  mu_nom_r=%.15f, C_alpha_w=%.6f N/rad, alpha_peak=%.6f deg\n', ...
    rear_entry.mu_nom, rear_entry.C_alpha_N_rad, rear_entry.alpha_peak_deg);
fprintf('  RMSE=%.4f N (val=%.4f N), MaxErr=%.4f N, SlopeRelErr=%.6f%%\n', ...
    rear_entry.fit_rmse_n, rear_entry.validation_rmse_n, rear_entry.fit_max_err_n, ...
    100*rear_entry.slope_relative_error);
fprintf('  Post-peak 0-40 deg: min_dFy=%.2f, max_dFy_postpeak=%.2f N/rad, Fy(40deg)=%.2f N (%.2f%% of D_w)\n', ...
    rear_entry.ext_0_40_deg.post_peak_min_slope_N_rad, ...
    rear_entry.ext_0_40_deg.post_peak_max_slope_N_rad, ...
    rear_entry.ext_0_40_deg.Fy_at_40deg_N, ...
    100*rear_entry.ext_0_40_deg.Fy_at_40deg_N / coeff_r.D);

fprintf('\nS1 Baseline Fz_w = %.1f N\n', p_s1.Fz);
fprintf('  refit_max_coeff_diff = %.3e\n', s1_entry.refit_max_coeff_diff);
fprintf('  alpha_peak=%.6f deg, RMSE=%.4f N, MaxErr=%.4f N, Fy(40deg)=%.2f N (%.2f%% of D_w)\n', ...
    s1_entry.alpha_peak_deg, s1_entry.fit_rmse_n, s1_entry.fit_max_err_n, ...
    s1_entry.ext_0_40_deg.Fy_at_40deg_N, 100*s1_entry.ext_0_40_deg.Fy_at_40deg_N / p_s1.D);
fprintf('  Post-peak strictly decreasing over (peak, 40 deg]: S1=%d, Front=%d, Rear=%d\n', ...
    s1_entry.ext_0_40_deg.strictly_decreasing_post_peak, ...
    front_entry.ext_0_40_deg.strictly_decreasing_post_peak, ...
    rear_entry.ext_0_40_deg.strictly_decreasing_post_peak);
fprintf('Axle envelope abs diffs: front=%.3e N, rear=%.3e N\n', ...
    axle_check.D_f_envelope_abs_diff, axle_check.D_r_envelope_abs_diff);
fprintf('Static understeer gradient K_us = %.4f deg/g\n', axle_check.understeer_gradient_deg_per_g);
fprintf('Saved:\n  %s\n  %s\n', json_path, mat_path);
end

function entry = build_tire_summary(label, Fz_w, coeff, ref, fit, alpha_max_rad, alpha_ext_rad, alpha_ext_deg)
entry = struct();
entry.label = label;
entry.Fz_w_N = Fz_w;
entry.B = coeff.B;
entry.C = coeff.C;
entry.D_w = coeff.D;
entry.E = coeff.E;
entry.mu_nom = coeff.D / Fz_w;
entry.C_alpha_N_rad = coeff.B * coeff.C * coeff.D;
entry.official_cornering_stiffness_N_rad = ref.cornering_stiffness;
entry.official_Fy_zero_offset_N = ref.Fy_zero;
entry.alpha_official_max_rad = alpha_max_rad;
entry.alpha_official_max_deg = rad2deg(alpha_max_rad);

% Exact peak via fminbnd
[alpha_peak_rad, neg_peak] = fminbnd(@(a) -eval_pacejka(coeff, a), 0, alpha_max_rad, ...
    optimset('TolX', 1e-12));
entry.alpha_peak_rad = alpha_peak_rad;
entry.alpha_peak_deg = rad2deg(alpha_peak_rad);
entry.Fy_peak_N = -neg_peak;
entry.fit_rmse_n = fit.rmse_n;
entry.fit_max_err_n = fit.max_abs_error_n;
entry.validation_rmse_n = fit.validation_rmse_n;
entry.validation_max_err_n = fit.validation_max_error_n;
entry.normalized_rmse = fit.normalized_rmse;
entry.normalized_max_error = fit.normalized_max_error;
entry.slope_relative_error = fit.slope_relative_error;

% Official MF52 positive-side peak angle for direct comparison
pos_mask = ref.alpha >= 0;
[fy_off_max, idx_off] = max(ref.Fy(pos_mask));
alpha_pos = ref.alpha(pos_mask);
entry.official_pos_peak_alpha_deg = rad2deg(alpha_pos(idx_off));
entry.official_pos_peak_Fy_N = fy_off_max;

% 0-40 deg analytical extension analysis
Fy_ext = eval_pacejka(coeff, alpha_ext_rad);
dFy_ext = eval_pacejka_deriv(coeff, alpha_ext_rad);

post_mask = alpha_ext_rad > (alpha_peak_rad + 1e-4);
tail_15_40_mask = alpha_ext_deg >= 15.0;

ext = struct();
ext.angle_range_deg = [0.0, 40.0];
ext.all_finite_positive_gt0 = all(isfinite(Fy_ext)) && all(Fy_ext(2:end) > 0);
ext.strictly_decreasing_post_peak = all(dFy_ext(post_mask) < 0);
ext.strictly_decreasing_15_to_40_deg = all(dFy_ext(tail_15_40_mask) < 0);
ext.post_peak_min_slope_N_rad = min(dFy_ext(post_mask));
ext.post_peak_max_slope_N_rad = max(dFy_ext(post_mask));
ext.slope_15_to_40_min_N_rad = min(dFy_ext(tail_15_40_mask));
ext.slope_15_to_40_max_N_rad = max(dFy_ext(tail_15_40_mask));
ext.Fy_at_15deg_N = eval_pacejka(coeff, deg2rad(15.0));
ext.Fy_at_official_max_N = eval_pacejka(coeff, alpha_max_rad);
ext.Fy_at_20deg_N = eval_pacejka(coeff, deg2rad(20.0));
ext.Fy_at_25deg_N = eval_pacejka(coeff, deg2rad(25.0));
ext.Fy_at_30deg_N = eval_pacejka(coeff, deg2rad(30.0));
ext.Fy_at_35deg_N = eval_pacejka(coeff, deg2rad(35.0));
ext.Fy_at_40deg_N = eval_pacejka(coeff, deg2rad(40.0));
ext.dFy_at_15deg_N_rad = eval_pacejka_deriv(coeff, deg2rad(15.0));
ext.dFy_at_20deg_N_rad = eval_pacejka_deriv(coeff, deg2rad(20.0));
ext.dFy_at_30deg_N_rad = eval_pacejka_deriv(coeff, deg2rad(30.0));
ext.dFy_at_40deg_N_rad = eval_pacejka_deriv(coeff, deg2rad(40.0));
ext.Fy_40deg_ratio_to_peak = ext.Fy_at_40deg_N / coeff.D;
entry.ext_0_40_deg = ext;
end

function Fy = eval_pacejka(p, alpha)
z = p.B .* alpha;
Fy = p.D .* sin(p.C .* atan(z - p.E .* (z - atan(z))));
end

function dFy = eval_pacejka_deriv(p, alpha)
z = p.B .* alpha;
u = z - p.E .* (z - atan(z));
du_dz = 1.0 - p.E .* (1.0 - 1.0 ./ (1.0 + z.^2));
phi = p.C .* atan(u);
dphi_du = p.C ./ (1.0 + u.^2);
dFy = p.D .* cos(phi) .* dphi_du .* du_dz .* p.B;
end
