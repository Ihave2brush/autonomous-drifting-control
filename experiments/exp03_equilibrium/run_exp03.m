function summary = run_exp03(override_opts)
%RUN_EXP03 Execute Experiment 3: Steady-state circular drift equilibria,
% (V, R, mu) bifurcation parameter sweeps, 3D/5D exact Symbolic linearization,
% ZOH discretization, eigenvalues, and controllability analysis.
%
% Reads frozen config/vehicle_params.json and config/test_protocol.json.
% Outputs:
%   - config/equilibrium_spec.json (version "1.0")
%   - results/exp03_equilibrium/exp03_equilibrium_summary.json
%   - results/exp03_equilibrium/exp03_results.mat
%   - results/exp03_equilibrium/sweep_{V,R,mu}.csv

if nargin < 1 || isempty(override_opts)
    override_opts = struct();
end

root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(root, 'models'));

params = load_vehicle_params(fullfile(root, 'config', 'vehicle_params.json'));
proto  = jsondecode(fileread(fullfile(root, 'config', 'test_protocol.json')));

out_dir = fullfile(root, 'results', 'exp03_equilibrium');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

% Read nominal operating condition from test_protocol.json (with optional override)
nom_proto = proto.experiments.exp03_equilibrium.nominal;
R_nom = get_opt(override_opts, 'R_star', double(nom_proto.R_m));
V_nom = get_opt(override_opts, 'V_star', double(nom_proto.V_m_s));
mu_nom_scale = get_opt(override_opts, 'mu_scale', double(nom_proto.mu_scale));
dir_str = get_opt(override_opts, 'direction', char(nom_proto.direction));
Ts_ctrl = double(proto.simulation.Ts_ctrl);

fprintf('\n=== Experiment 3: Steady-State Drift Equilibria & 3D/5D Linearization ===\n');
fprintf('Nominal operating point: R*=%.2f m, V*=%.2f m/s, mu_scale=%.3f, dir=%s (r*=%.4f rad/s, a_c=%.3f g)\n', ...
    R_nom, V_nom, mu_nom_scale, dir_str, V_nom / R_nom, (V_nom^2 / R_nom) / params.g);

% 1. Nominal condition: find both normal grip & countersteer drift equilibria
eq_opts = struct('mu_scale', mu_nom_scale, 'direction', dir_str, ...
    'solver_backend', 'base_matlab', 'tol_res', 1e-11);
res_nom = solve_equilibrium(V_nom, R_nom, params, eq_opts);

assert(res_nom.has_normal, 'run_exp03:NoNormalEq', ...
    'No normal grip equilibrium found at nominal condition.');
assert(res_nom.has_drift, 'run_exp03:NoDriftEq', ...
    'No feasible countersteer drift equilibrium found at nominal (V=%.2f, R=%.2f, mu_scale=%.3f).', ...
    V_nom, R_nom, mu_nom_scale);

lin_opts = struct('mu_scale', mu_nom_scale, 'Ts', Ts_ctrl, ...
    'fd_steps', [1e-6, 1e-7], 'check_fd', true);
lin_norm  = linearize_vehicle(res_nom.normal.x5_star, res_nom.normal.u_star, R_nom, params, lin_opts);
lin_drift = linearize_vehicle(res_nom.drift.x5_star,  res_nom.drift.u_star,  R_nom, params, lin_opts);

% Gate P2 checks at nominal drift equilibrium
assert(res_nom.drift.residual_inf < 1e-8, 'Gate P2 fail: drift residual >= 1e-8.');
assert(res_nom.drift.r_star > 0 && res_nom.drift.beta_rad < 0 && res_nom.drift.delta_rad < 0, ...
    'Gate P2 fail: countersteer sign condition violated.');
assert(res_nom.drift.Fx_r_ratio <= 0.90, 'Gate P2 fail: Fx_r* > 0.90 * mu_r * Fz_r.');
assert(lin_drift.is_unstable_3d && lin_drift.is_unstable_5d, ...
    'Gate P2 fail: drift equilibrium must have >= 1 unstable eigenvalue.');
assert(lin_drift.ctrb_3d_cont.is_controllable && lin_drift.ctrb_5d_cont.is_controllable && ...
       lin_drift.ctrb_3d_disc.is_controllable && lin_drift.ctrb_5d_disc.is_controllable, ...
    'Gate P2 fail: 3D and 5D systems must be full-rank controllable.');
assert(lin_drift.fd_check.max_diff_overall < 1e-7, ...
    'Gate P2 fail: Symbolic vs FD Jacobian diff >= 1e-7.');

print_nominal_table(res_nom.normal, lin_norm, res_nom.drift, lin_drift);

% Also document baseline (V=12, R=25, mu=1.0) bifurcation finding if nominal differs
dry12_check = solve_equilibrium(12.0, 25.0, params, struct('mu_scale', 1.0, 'direction', 'CCW'));

% 2. Generalization radii R = 20 m and R = 30 m (matched-a_c pairs from test_protocol.json)
gen_equilibria = struct();
if isfield(proto.skidpad, 'R_generalization_matched_ac')
    gen_pairs = proto.skidpad.R_generalization_matched_ac;
    for k = 1:numel(gen_pairs)
        Rg = double(gen_pairs(k).R_m);
        Vg = double(gen_pairs(k).V_m_s);
        res_g = solve_equilibrium(Vg, Rg, params, eq_opts);
        assert(res_g.has_drift, 'run_exp03:NoGenDrift', ...
            'No drift equilibrium at generalization R=%.1f m, V=%.3f m/s.', Rg, Vg);
        lin_g = linearize_vehicle(res_g.drift.x5_star, res_g.drift.u_star, Rg, params, lin_opts);
        key = sprintf('R_%d_m', round(Rg));
        gen_equilibria.(key) = pack_eq_with_lin(res_g.drift, lin_g);
        fprintf('Generalization R=%.1f m (V=%.2f m/s, mu_scale=%.3f): beta*=%.3fd, delta*=%.3fd, Fx*=%.1f N (%.3f), af*=%.2fd, ar*=%.2fd, maxRe=%.3f, res=%.2e\n', ...
            Rg, Vg, mu_nom_scale, res_g.drift.beta_deg, res_g.drift.delta_deg, ...
            res_g.drift.Fx_r_N, res_g.drift.Fx_r_ratio, res_g.drift.alpha_f_deg, res_g.drift.alpha_r_deg, ...
            lin_g.max_real_eig_A3, res_g.drift.residual_inf);
    end
else
    R_gen_list = double(proto.skidpad.R_generalization(:)).';
    for k = 1:numel(R_gen_list)
        Rg = R_gen_list(k);
        Vg = V_nom * sqrt(Rg / R_nom);
        res_g = solve_equilibrium(Vg, Rg, params, eq_opts);
        assert(res_g.has_drift, 'run_exp03:NoGenDrift', ...
            'No drift equilibrium at generalization R=%.1f m, V=%.3f m/s.', Rg, Vg);
        lin_g = linearize_vehicle(res_g.drift.x5_star, res_g.drift.u_star, Rg, params, lin_opts);
        key = sprintf('R_%d_m', round(Rg));
        gen_equilibria.(key) = pack_eq_with_lin(res_g.drift, lin_g);
    end
end

% 3. Parameter Sweeps: V in [8..16.5], R in [15..35], mu_scale in [0.5..1.15]
%    (both at nominal V=V_nom and V=12.0 m/s dry-vs-watered comparison!)
sw_proto = proto.experiments.exp03_equilibrium.sweeps;

V_base = double(sw_proto.V_m_s.values(:)).';
V_grid = unique(round([V_base, V_nom, 14.50:0.05:15.60], 4));

R_base = double(sw_proto.R_m.values(:)).';
R_grid = unique(round([R_base, 20.0, 25.0, 30.0, R_nom, 22.50:0.25:26.50], 4));

mu_base = double(sw_proto.mu_scale.values(:)).';
mu_grid = unique(round([mu_base, mu_nom_scale, 0.58:0.01:0.70, 0.90:0.01:1.08], 4));

fprintf('\nRunning parameter sweeps: V (%d pts), R (%d pts), mu@V%.2f (%d pts), mu@V12.0 (%d pts)...\n', ...
    numel(V_grid), numel(R_grid), V_nom, numel(mu_grid), numel(mu_grid));

V_sweep      = run_1d_sweep('V',  V_grid,  V_nom, R_nom, mu_nom_scale, dir_str, Ts_ctrl, params);
R_sweep      = run_1d_sweep('R',  R_grid,  V_nom, R_nom, mu_nom_scale, dir_str, Ts_ctrl, params);
mu_sweep     = run_1d_sweep('mu', mu_grid, V_nom, R_nom, mu_nom_scale, dir_str, Ts_ctrl, params);
mu_sweep_V12 = run_1d_sweep('mu', mu_grid, 12.0,  R_nom, mu_nom_scale, dir_str, Ts_ctrl, params);

fprintf('  V sweep drift existence (R=%.1f, mu=1.0):     %d / %d pts (V in [%.2f, %.2f] m/s)\n', ...
    R_nom, sum(V_sweep.has_drift), numel(V_grid), ...
    min_or_nan(V_sweep.V_m_s(V_sweep.has_drift)), max_or_nan(V_sweep.V_m_s(V_sweep.has_drift)));
fprintf('  R sweep drift existence (V=%.2f, mu=1.0):    %d / %d pts (R in [%.2f, %.2f] m)\n', ...
    V_nom, sum(R_sweep.has_drift), numel(R_grid), ...
    min_or_nan(R_sweep.R_m(R_sweep.has_drift)), max_or_nan(R_sweep.R_m(R_sweep.has_drift)));
fprintf('  mu sweep drift existence (V=%.2f, R=%.1f):    %d / %d pts (mu_scale in [%.3f, %.3f])\n', ...
    V_nom, R_nom, sum(mu_sweep.has_drift), numel(mu_grid), ...
    min_or_nan(mu_sweep.mu_scale(mu_sweep.has_drift)), max_or_nan(mu_sweep.mu_scale(mu_sweep.has_drift)));
fprintf('  mu sweep drift existence (V=12.0, R=25 ref):  %d / %d pts (mu_scale in [%.3f, %.3f])\n', ...
    sum(mu_sweep_V12.has_drift), numel(mu_grid), ...
    min_or_nan(mu_sweep_V12.mu_scale(mu_sweep_V12.has_drift)), max_or_nan(mu_sweep_V12.mu_scale(mu_sweep_V12.has_drift)));

% Save CSV tables for each sweep
write_sweep_csv(fullfile(out_dir, 'sweep_V.csv'),      'V_m_s',    V_sweep.V_m_s,         V_sweep);
write_sweep_csv(fullfile(out_dir, 'sweep_R.csv'),      'R_m',      R_sweep.R_m,           R_sweep);
write_sweep_csv(fullfile(out_dir, 'sweep_mu.csv'),     'mu_scale', mu_sweep.mu_scale,     mu_sweep);
write_sweep_csv(fullfile(out_dir, 'sweep_mu_V12.csv'), 'mu_scale', mu_sweep_V12.mu_scale, mu_sweep_V12);

% 4. Freeze config/equilibrium_spec.json (version "1.0")
eq_spec = struct();
eq_spec.version = '1.0';
eq_spec.freeze_date = char(datetime('now', 'TimeZone', 'UTC', 'Format', 'yyyy-MM-dd'));
eq_spec.generated_utc = char(datetime('now', 'TimeZone', 'UTC', 'Format', 'yyyy-MM-dd''T''HH:mm:ss''Z'''));
eq_spec.vehicle_params_version = params.version;
eq_spec.test_protocol_version = proto.version;
eq_spec.solver_backend = 'base_matlab';
eq_spec.Ts_ctrl_s = Ts_ctrl;
eq_spec.nominal_condition = struct( ...
    'R_star_m', R_nom, ...
    'V_star_m_s', V_nom, ...
    'r_star_rad_s', res_nom.r_star, ...
    'mu_scale', mu_nom_scale, ...
    'direction', dir_str, ...
    'a_c_m_s2', res_nom.a_c_m_s2, ...
    'a_c_g', res_nom.a_c_g, ...
    'a_c_over_mu_r_g', res_nom.a_c_over_mu_r_g);
eq_spec.nominal = struct( ...
    'normal', pack_eq_with_lin(res_nom.normal, lin_norm), ...
    'drift',  pack_eq_with_lin(res_nom.drift,  lin_drift));
eq_spec.R_generalization = gen_equilibria;
eq_spec.bifurcation_notes = struct( ...
    'adr', 'ADR-009 / ADR-012', ...
    'bifurcation_law', 'Feasible countersteer drift exists in a_c/(mu_r*g) in [0.805, 0.900]', ...
    'dry_V12_R25_mu1_has_drift', dry12_check.has_drift, ...
    'dry_V12_R25_mu1_has_normal', dry12_check.has_normal, ...
    'drift_existence_V_range_m_s', [min_or_nan(V_sweep.V_m_s(V_sweep.has_drift)), max_or_nan(V_sweep.V_m_s(V_sweep.has_drift))], ...
    'drift_existence_R_range_m', [min_or_nan(R_sweep.R_m(R_sweep.has_drift)), max_or_nan(R_sweep.R_m(R_sweep.has_drift))], ...
    'drift_existence_mu_scale_nominal_range', [min_or_nan(mu_sweep.mu_scale(mu_sweep.has_drift)), max_or_nan(mu_sweep.mu_scale(mu_sweep.has_drift))], ...
    'drift_existence_mu_scale_V12_range', [min_or_nan(mu_sweep_V12.mu_scale(mu_sweep_V12.has_drift)), max_or_nan(mu_sweep_V12.mu_scale(mu_sweep_V12.has_drift))]);

spec_path = fullfile(root, 'config', 'equilibrium_spec.json');
write_json_file(spec_path, eq_spec);

% 5. Save Exp 3 summary JSON (directly compatible with plotting/plot_fig2_equilibrium.m!)
summary = struct();
summary.schema_version = '1.0';
summary.generated_utc = eq_spec.generated_utc;
summary.matlab_version = version;
summary.vehicle_params_version = params.version;
summary.test_protocol_version = proto.version;
summary.nominal = struct( ...
    'R_star_m', R_nom, ...
    'V_star_m_s', V_nom, ...
    'mu_scale', mu_nom_scale, ...
    'direction', dir_str, ...
    'normal', pack_eq_with_lin(res_nom.normal, lin_norm), ...
    'drift',  pack_eq_with_lin(res_nom.drift,  lin_drift), ...
    'eig_norm_real', real(lin_norm.eig_A3(:)).', ...
    'eig_norm_imag', imag(lin_norm.eig_A3(:)).', ...
    'eig_drift_real', real(lin_drift.eig_A3(:)).', ...
    'eig_drift_imag', imag(lin_drift.eig_A3(:)).');
summary.V_sweep = V_sweep;
summary.R_sweep = R_sweep;
summary.mu_sweep = mu_sweep;
summary.mu_sweep_V12 = mu_sweep_V12;
summary.R_generalization = gen_equilibria;
summary.bifurcation_notes = eq_spec.bifurcation_notes;

sum_path = fullfile(out_dir, 'exp03_equilibrium_summary.json');
write_json_file(sum_path, summary);

% Also build eq_plot_data struct for MAT compatibility with plot_fig2_equilibrium.m
eq_plot_data = struct();
eq_plot_data.V_vec = V_sweep.V_m_s;
eq_plot_data.V_nom = V_nom;
eq_plot_data.R_nom = R_nom;
eq_plot_data.mu_nom_scale = mu_nom_scale;
eq_plot_data.beta_drift_deg = V_sweep.beta_drift_deg;
eq_plot_data.delta_drift_deg = V_sweep.delta_drift_deg;
eq_plot_data.beta_norm_deg = V_sweep.beta_norm_deg;
eq_plot_data.eig_norm = lin_norm.eig_A3(:).';
eq_plot_data.eig_drift = V_sweep.eig_drift_real + 1i * V_sweep.eig_drift_imag;
eq_plot_data.eig_nom_drift = lin_drift.eig_A3(:).';
eq_plot_data.nom_beta_deg = res_nom.drift.beta_deg;

mat_path = fullfile(out_dir, 'exp03_results.mat');
save(mat_path, 'summary', 'eq_spec', 'eq_plot_data', ...
    'res_nom', 'lin_norm', 'lin_drift', 'V_sweep', 'R_sweep', 'mu_sweep', 'mu_sweep_V12', 'params');

fprintf('\nSaved:\n  %s\n  %s\n  %s\n', spec_path, sum_path, mat_path);
end

% =========================================================================
% Helpers
% =========================================================================
function sw = run_1d_sweep(kind, grid_vals, V_nom, R_nom, mu_nom_scale, dir_str, Ts_ctrl, params)
n = numel(grid_vals);
sw = struct();
sw.kind = kind;
if strcmp(kind, 'V'),  sw.V_m_s    = grid_vals; end
if strcmp(kind, 'R'),  sw.R_m      = grid_vals; end
if strcmp(kind, 'mu'), sw.mu_scale = grid_vals; end

sw.has_normal = false(1, n);
sw.has_drift  = false(1, n);
sw.beta_norm_deg  = nan(1, n);
sw.delta_norm_deg = nan(1, n);
sw.Fx_norm_N      = nan(1, n);
sw.beta_drift_deg  = nan(1, n);
sw.delta_drift_deg = nan(1, n);
sw.Fx_drift_N      = nan(1, n);
sw.Fx_drift_ratio  = nan(1, n);
sw.alpha_f_drift_deg = nan(1, n);
sw.alpha_r_drift_deg = nan(1, n);
sw.residual_drift_inf = nan(1, n);
sw.max_real_eig_A3_drift = nan(1, n);
sw.max_real_eig_A3_norm  = nan(1, n);
sw.eig_drift_real = [];
sw.eig_drift_imag = [];

for k = 1:n
    V = V_nom; R = R_nom; ms = mu_nom_scale;
    if strcmp(kind, 'V'),  V  = grid_vals(k); end
    if strcmp(kind, 'R'),  R  = grid_vals(k); end
    if strcmp(kind, 'mu'), ms = grid_vals(k); end

    res = solve_equilibrium(V, R, params, struct('mu_scale', ms, 'direction', dir_str, 'tol_res', 1e-11));
    if res.has_normal
        sw.has_normal(k) = true;
        sw.beta_norm_deg(k)  = res.normal.beta_deg;
        sw.delta_norm_deg(k) = res.normal.delta_deg;
        sw.Fx_norm_N(k)      = res.normal.Fx_r_N;
        ln = linearize_vehicle(res.normal.x5_star, res.normal.u_star, R, params, ...
            struct('mu_scale', ms, 'Ts', Ts_ctrl, 'check_fd', false));
        sw.max_real_eig_A3_norm(k) = ln.max_real_eig_A3;
    end
    if res.has_drift
        sw.has_drift(k) = true;
        sw.beta_drift_deg(k)    = res.drift.beta_deg;
        sw.delta_drift_deg(k)   = res.drift.delta_deg;
        sw.Fx_drift_N(k)        = res.drift.Fx_r_N;
        sw.Fx_drift_ratio(k)    = res.drift.Fx_r_ratio;
        sw.alpha_f_drift_deg(k) = res.drift.alpha_f_deg;
        sw.alpha_r_drift_deg(k) = res.drift.alpha_r_deg;
        sw.residual_drift_inf(k) = res.drift.residual_inf;
        ld = linearize_vehicle(res.drift.x5_star, res.drift.u_star, R, params, ...
            struct('mu_scale', ms, 'Ts', Ts_ctrl, 'check_fd', false));
        sw.max_real_eig_A3_drift(k) = ld.max_real_eig_A3;
        sw.eig_drift_real = [sw.eig_drift_real, real(ld.eig_A3(:)).']; %#ok<AGROW>
        sw.eig_drift_imag = [sw.eig_drift_imag, imag(ld.eig_A3(:)).']; %#ok<AGROW>
    end
end
end

function s = pack_eq_with_lin(eq, lin)
s = struct();
s.branch_type = eq.branch_type;
s.V_m_s = eq.V_m_s;
s.R_m = eq.R_m;
s.mu_scale = eq.mu_scale;
s.direction_sign = eq.direction_sign;
s.vx_star = eq.vx_star;
s.vy_star = eq.vy_star;
s.r_star = eq.r_star;
s.beta_rad = eq.beta_rad;
s.beta_deg = eq.beta_deg;
s.delta_rad = eq.delta_rad;
s.delta_deg = eq.delta_deg;
s.Fx_r_N = eq.Fx_r_N;
s.Fx_r_ratio = eq.Fx_r_ratio;
s.alpha_f_rad = eq.alpha_f_rad;
s.alpha_f_deg = eq.alpha_f_deg;
s.alpha_r_rad = eq.alpha_r_rad;
s.alpha_r_deg = eq.alpha_r_deg;
s.Fy_f_N = eq.Fy_f_N;
s.Fy_r_N = eq.Fy_r_N;
s.Fy_r_cap_N = eq.Fy_r_cap_N;
s.alpha_f_in_official_domain = eq.alpha_f_in_official_domain;
s.alpha_r_in_official_domain = eq.alpha_r_in_official_domain;
s.residual_inf = eq.residual_inf;
s.iterations = eq.iterations;
s.x3_star = eq.x3_star(:).';
s.x5_star = eq.x5_star(:).';
s.u_star = eq.u_star(:).';
s.Ts_s = lin.Ts;
s.A3 = lin.A3;
s.B3 = lin.B3;
s.Ad3 = lin.Ad3;
s.Bd3 = lin.Bd3;
s.A5 = lin.A5;
s.B5 = lin.B5;
s.Ad5 = lin.Ad5;
s.Bd5 = lin.Bd5;
s.eig_A3_real = real(lin.eig_A3(:)).';
s.eig_A3_imag = imag(lin.eig_A3(:)).';
s.eig_Ad3_real = real(lin.eig_Ad3(:)).';
s.eig_Ad3_imag = imag(lin.eig_Ad3(:)).';
s.eig_A5_real = real(lin.eig_A5(:)).';
s.eig_A5_imag = imag(lin.eig_A5(:)).';
s.eig_Ad5_real = real(lin.eig_Ad5(:)).';
s.eig_Ad5_imag = imag(lin.eig_Ad5(:)).';
s.max_real_eig_A3 = lin.max_real_eig_A3;
s.max_abs_eig_Ad3 = lin.max_abs_eig_Ad3;
s.is_unstable_3d = lin.is_unstable_3d;
s.is_unstable_5d = lin.is_unstable_5d;
s.ctrb_3d_cont = lin.ctrb_3d_cont;
s.ctrb_5d_cont = lin.ctrb_5d_cont;
s.ctrb_3d_disc = lin.ctrb_3d_disc;
s.ctrb_5d_disc = lin.ctrb_5d_disc;
s.fd_check = lin.fd_check;
end

function print_nominal_table(eq_n, lin_n, eq_d, lin_d)
fprintf('\n--- Nominal Equilibria Summary ---\n');
fprintf('%-12s | %8s | %8s | %9s | %7s | %8s | %8s | %9s | %9s | %s\n', ...
    'Branch', 'beta*[d]', 'delta*[d]', 'Fx_r*[N]', 'Fx/q_r', 'af*[d]', 'ar*[d]', 'res_inf', 'maxRe(A3)', '5D Ctrb');
fprintf('%s\n', repmat('-', 1, 108));
fprintf('%-12s | %+8.3f | %+8.3f | %9.2f | %7.4f | %+8.3f | %+8.3f | %9.2e | %+9.4f | rank=%d/%d\n', ...
    'Normal Grip', eq_n.beta_deg, eq_n.delta_deg, eq_n.Fx_r_N, eq_n.Fx_r_ratio, ...
    eq_n.alpha_f_deg, eq_n.alpha_r_deg, eq_n.residual_inf, lin_n.max_real_eig_A3, ...
    lin_n.ctrb_5d_disc.rank_scaled, lin_n.ctrb_5d_disc.n);
fprintf('%-12s | %+8.3f | %+8.3f | %9.2f | %7.4f | %+8.3f | %+8.3f | %9.2e | %+9.4f | rank=%d/%d\n', ...
    'Drift Target', eq_d.beta_deg, eq_d.delta_deg, eq_d.Fx_r_N, eq_d.Fx_r_ratio, ...
    eq_d.alpha_f_deg, eq_d.alpha_r_deg, eq_d.residual_inf, lin_d.max_real_eig_A3, ...
    lin_d.ctrb_5d_disc.rank_scaled, lin_d.ctrb_5d_disc.n);
fprintf('  Normal eig(A3): %s\n', fmt_eigs(lin_n.eig_A3));
fprintf('  Drift  eig(A3): %s\n', fmt_eigs(lin_d.eig_A3));
fprintf('  Drift  eig(A5): %s\n', fmt_eigs(lin_d.eig_A5));
fprintf('  Drift  FD Jacobian max diff: %.3e (tol < 1e-7)\n', lin_d.fd_check.max_diff_overall);
fprintf('  Drift  5D Ctrb cond (cont/disc scaled): %.2e / %.2e\n', ...
    lin_d.ctrb_5d_cont.cond_scaled, lin_d.ctrb_5d_disc.cond_scaled);
end

function str = fmt_eigs(e)
parts = cell(numel(e), 1);
for i = 1:numel(e)
    if abs(imag(e(i))) < 1e-9
        parts{i} = sprintf('%+.4f', real(e(i)));
    else
        parts{i} = sprintf('%+.4f%+.4fi', real(e(i)), imag(e(i)));
    end
end
str = strjoin(parts, ', ');
end

function write_sweep_csv(path, xcol, xvals, sw)
fid = fopen(path, 'w');
assert(fid > 0, 'Cannot open CSV: %s', path);
c = onCleanup(@() fclose(fid));
fprintf(fid, '%s,has_normal,beta_norm_deg,delta_norm_deg,Fx_norm_N,max_re_eig_norm,has_drift,beta_drift_deg,delta_drift_deg,Fx_drift_N,Fx_drift_ratio,alpha_f_drift_deg,alpha_r_drift_deg,residual_drift_inf,max_re_eig_drift\n', xcol);
for k = 1:numel(xvals)
    fprintf(fid, '%.6f,%d,%.8f,%.8f,%.6f,%.8f,%d,%.8f,%.8f,%.6f,%.8f,%.8f,%.8f,%.6e,%.8f\n', ...
        xvals(k), sw.has_normal(k), sw.beta_norm_deg(k), sw.delta_norm_deg(k), sw.Fx_norm_N(k), ...
        sw.max_real_eig_A3_norm(k), sw.has_drift(k), sw.beta_drift_deg(k), sw.delta_drift_deg(k), ...
        sw.Fx_drift_N(k), sw.Fx_drift_ratio(k), sw.alpha_f_drift_deg(k), sw.alpha_r_drift_deg(k), ...
        sw.residual_drift_inf(k), sw.max_real_eig_A3_drift(k));
end
end

function write_json_file(path, data)
fid = fopen(path, 'w');
assert(fid > 0, 'Cannot open JSON for writing: %s', path);
c = onCleanup(@() fclose(fid));
fwrite(fid, jsonencode(data, 'PrettyPrint', true), 'char');
end

function v = min_or_nan(x)
if isempty(x), v = NaN; else, v = min(x); end
end

function v = max_or_nan(x)
if isempty(x), v = NaN; else, v = max(x); end
end

function val = get_opt(opts, field, default_val)
if isfield(opts, field) && ~isempty(opts.(field))
    val = opts.(field);
else
    val = default_val;
end
end
