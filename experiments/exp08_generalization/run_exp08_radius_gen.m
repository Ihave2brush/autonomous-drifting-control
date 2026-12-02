function summary = run_exp08_radius_gen()
%RUN_EXP08_RADIUS_GEN Cross-radius generalization benchmark (R = 20 m and R = 30 m)
% across all four 5D drift controllers:
%   - LQR-5D       (re-solved DARE at eq_R with frozen Q_5, R)
%   - Linear-MPC   (re-linearized at eq_R with frozen Q_5, R, N_p=25, terminal P_5)
%   - NMPC         (exact nonlinear dynamics at R* with frozen Q_5, R, N_p=25, terminal P_5)
%   - RL-DR-Hist   (ZERO-SHOT transfer: exact frozen R*=25 m MLP weights, no retraining!)
%
% Evaluates 10 standardized scenarios per radius (4x Exp 4A, 2x Exp 4B,
% 2x Exp 5B, Exp 6B low-mu patch, Exp 6C-2 pure rear-axle drop) under the
% unified 500 Hz RK4 / 50 Hz ZOH harness (eval/run_closed_loop_sim.m).
%
% Outputs:
%   - results/exp08_generalization/exp08_radius_generalization_summary.json
%   - results/exp08_generalization/exp08_radius_generalization_table.csv
%   - results/exp08_generalization/<R_tag>_<ctrl>_<case>_timeseries.csv (representative)
%   - results/ieee_tables/table4_radius_generalization.tex

root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(root, 'config'), fullfile(root, 'models'), ...
        fullfile(root, 'controllers'), fullfile(root, 'controllers', 'generated'), ...
        fullfile(root, 'eval'));

out_dir = fullfile(root, 'results', 'exp08_generalization');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end
tbl_dir = fullfile(root, 'results', 'ieee_tables');
if ~exist(tbl_dir, 'dir'), mkdir(tbl_dir); end

params = load_vehicle_params(fullfile(root, 'config', 'vehicle_params.json'));
proto  = jsondecode(fileread(fullfile(root, 'config', 'test_protocol.json')));
spec   = jsondecode(fileread(fullfile(root, 'config', 'equilibrium_spec.json')));
w_base = jsondecode(fileread(fullfile(root, 'config', 'tier1_weights.json')));

T_sim = double(proto.simulation.T_sim);
Q5    = double(w_base.Q_5);
R_w   = double(w_base.R);
N_p   = round(double(w_base.N_p));

rad_keys = {'R_20_m', 'R_30_m'};
ctrl_names = {'LQR-5D', 'Linear-MPC', 'NMPC', 'RL-DR-Hist'};

fprintf('\n========================================================================\n');
fprintf('  Experiment 8: Cross-Radius Generalization (R = 20 m & R = 30 m)\n');
fprintf('  Matched a_c = 9.00 m/s^2 | RL-DR-Hist evaluated ZERO-SHOT (R=25m wts)\n');
fprintf('========================================================================\n');

summary = struct();
summary.schema_version = '1.0';
summary.generated_utc = char(datetime('now', 'TimeZone', 'UTC', 'Format', 'yyyy-MM-dd''T''HH:mm:ss''Z'''));
summary.vehicle_params_version = char(params.version);
summary.test_protocol_version = char(proto.version);
summary.equilibrium_spec_version = char(spec.version);
summary.rl_transfer_mode = 'zero_shot_frozen_R25_weights';
summary.radii = struct();

csv_rows = {};

for ir = 1:numel(rad_keys)
    rk = rad_keys{ir};
    eq_g = spec.R_generalization.(rk);
    R_g = double(eq_g.R_m);
    V_g = double(eq_g.V_m_s);
    beta_g = double(eq_g.beta_rad);
    r_g = double(eq_g.r_star);
    x5_g = double(eq_g.x5_star(:));
    u_g  = double(eq_g.u_star(:));

    % Compute radius-specific DARE terminal cost P5 & gain K5 using frozen (Q5, R)
    [K5_g, P5_g, dare_g] = solve_dare_base(double(eq_g.Ad5), double(eq_g.Bd5), Q5, R_w);
    assert(dare_g.converged && dare_g.max_abs_cl_eig < 1.0, ...
        'DARE failed at %s (max|eig|=%.5f)', rk, dare_g.max_abs_cl_eig);

    w_g = struct('Q_5', Q5, 'R', R_w, 'P_5', P5_g, 'K_5', K5_g, 'N_p', N_p);

    fprintf('\n------------------------------------------------------------------------\n');
    fprintf('  Radius %s: R*=%.1f m, V*=%.2f m/s, r*=%.4f rad/s, beta*=%.3f deg, delta*=%.3f deg, Fx*=%.1f N\n', ...
        rk, R_g, V_g, r_g, rad2deg(beta_g), rad2deg(u_g(1)), u_g(2));
    fprintf('  DARE res=%.2e, max|cl_eig|=%.5f, alpha_f*=%.2f deg, alpha_r*=%.2f deg\n', ...
        dare_g.riccati_residual_rel, dare_g.max_abs_cl_eig, eq_g.alpha_f_deg, eq_g.alpha_r_deg);
    fprintf('------------------------------------------------------------------------\n');

    % Build all 4 controllers at this radius
    [fn_lqr,  st_lqr,  ~] = lqr_controller('5d', struct('eq_override', eq_g));
    [fn_lmpc, st_lmpc, ~] = linear_mpc(struct('override_eq', eq_g, 'override_weights', w_g));
    [fn_nmpc, st_nmpc, ~] = nmpc_controller(struct('override_eq', eq_g, 'override_weights', w_g, 'R_star', R_g));
    [fn_rl,   st_rl,   ~] = rl_policy_controller('RL-DR-Hist', struct('override_eq', eq_g));

    ctrls = { ...
        struct('name', 'LQR-5D',     'field', 'LQR_5D',     'fn', fn_lqr,  'st', st_lqr,  'backend', 'base_matlab'), ...
        struct('name', 'Linear-MPC', 'field', 'Linear_MPC', 'fn', fn_lmpc, 'st', st_lmpc, 'backend', 'base_matlab'), ...
        struct('name', 'NMPC',       'field', 'NMPC',       'fn', fn_nmpc, 'st', st_nmpc, 'backend', 'base_matlab'), ...
        struct('name', 'RL-DR-Hist', 'field', 'RL_DR_Hist', 'fn', fn_rl,   'st', st_rl,   'backend', 'pytorch_exported')};

    rad_res = struct();
    rad_res.R_m = R_g;
    rad_res.V_m_s = V_g;
    rad_res.r_star_rad_s = r_g;
    rad_res.beta_star_deg = rad2deg(beta_g);
    rad_res.delta_star_deg = rad2deg(u_g(1));
    rad_res.Fx_r_star_N = u_g(2);
    rad_res.alpha_f_star_deg = double(eq_g.alpha_f_deg);
    rad_res.alpha_r_star_deg = double(eq_g.alpha_r_deg);
    rad_res.dare_residual_rel = dare_g.riccati_residual_rel;
    rad_res.controllers = struct();

    for ic = 1:numel(ctrls)
        C = ctrls{ic};
        fprintf('\n  [%s @ %s]\n', C.name, rk);

        all_ms = [];

        % --- 1) Exp 4A (4 cases) ---
        c4a = proto.experiments.exp04a_steady_tracking.cases;
        m4a_list = cell(numel(c4a), 1);
        for k = 1:numel(c4a)
            ck = c4a(k);
            b0 = beta_g + deg2rad(double(ck.d_beta0_deg));
            x0 = [V_g * cos(b0); V_g * sin(b0); r_g + double(ck.d_r0_rad_s); ...
                  double(ck.d_er0_m); deg2rad(double(ck.d_echi0_deg))];
            sim = run_closed_loop_sim(x0, C.fn, C.st, params, struct( ...
                'T_sim', T_sim, 'R_star', R_g, 'u_init', u_g, 'warmup_calls', 2));
            m = evaluate_run(sim, eq_g, params, proto, struct( ...
                'controller_id', C.name, 'experiment_id', 'exp08_4a', ...
                'case_id', char(ck.id), 'solver_backend', C.backend));
            m4a_list{k} = m;
            all_ms = [all_ms; sim.step_compute_ms(1:sim.n_ctrl_exec)]; %#ok<AGROW>
        end
        m4a_rec = sum(cellfun(@(z) double(z.recovery_and_survival.recovered), m4a_list));
        m4a_max_eb = max(cellfun(@(z) z.attitude_and_speed_tracking.beta_rmse_deg, m4a_list));
        m4a_max_er = max(cellfun(@(z) z.path_tracking.e_r_rmse_m, m4a_list));

        % --- 2) Exp 4B (+3m, -3m) ---
        c4b = proto.experiments.exp04b_radial_recovery.cases;
        m4b_list = cell(numel(c4b), 1);
        for k = 1:numel(c4b)
            ck = c4b(k);
            x0 = [x5_g(1:3); double(ck.e_r0_m); deg2rad(double(ck.d_echi0_deg))];
            sim = run_closed_loop_sim(x0, C.fn, C.st, params, struct( ...
                'T_sim', T_sim, 'R_star', R_g, 'u_init', u_g, 'warmup_calls', 2));
            m = evaluate_run(sim, eq_g, params, proto, struct( ...
                'controller_id', C.name, 'experiment_id', 'exp08_4b', ...
                'case_id', char(ck.id), 'solver_backend', C.backend));
            m4b_list{k} = m;
            all_ms = [all_ms; sim.step_compute_ms(1:sim.n_ctrl_exec)]; %#ok<AGROW>
            if k == 1
                save_run_outputs(sim, m, out_dir, sprintf('%s_%s_4B_outer_p3m', rk, C.name));
            end
        end

        % --- 3) Exp 5B (B1, B2 impulses at t=5s) ---
        e5b = proto.experiments.exp05b_midrun_impulse;
        t_imp = double(e5b.t_impulse_s);
        m5b_list = cell(numel(e5b.cases), 1);
        for k = 1:numel(e5b.cases)
            ck = e5b.cases(k);
            sim = run_closed_loop_sim(x5_g, C.fn, C.st, params, struct( ...
                'T_sim', T_sim, 'R_star', R_g, 'u_init', u_g, 'warmup_calls', 2, ...
                'impulse', struct('t_s', t_imp, 'd_beta_deg', double(ck.d_beta_deg), ...
                                  'd_r_rad_s', double(ck.d_r_rad_s))));
            m = evaluate_run(sim, eq_g, params, proto, struct( ...
                'controller_id', C.name, 'experiment_id', 'exp08_5b', ...
                'case_id', char(ck.id), 't_ref_s', t_imp, 'solver_backend', C.backend));
            m5b_list{k} = m;
            all_ms = [all_ms; sim.step_compute_ms(1:sim.n_ctrl_exec)]; %#ok<AGROW>
            if k == 1
                save_run_outputs(sim, m, out_dir, sprintf('%s_%s_5B_B1', rk, C.name));
            end
        end

        % --- 4) Exp 6B (-30% low-mu patch [6.0, 7.5] s) ---
        e6b = proto.experiments.exp06b_mu_step_drop;
        td = double(e6b.t_drop_s(:)).';
        sim_6b = run_closed_loop_sim(x5_g, C.fn, C.st, params, struct( ...
            'T_sim', T_sim, 'R_star', R_g, 'u_init', u_g, 'warmup_calls', 2, ...
            'mu_patch', struct('t_start_s', td(1), 't_end_s', td(2), ...
                               'mu_scale_drop', double(e6b.mu_scale_drop), ...
                               'mu_scale_nominal', double(e6b.mu_scale_nominal))));
        m6b = evaluate_run(sim_6b, eq_g, params, proto, struct( ...
            'controller_id', C.name, 'experiment_id', 'exp08_6b', ...
            'case_id', '6B_mu_drop_070', 't_ref_s', td(1), 'solver_backend', C.backend));
        all_ms = [all_ms; sim_6b.step_compute_ms(1:sim_6b.n_ctrl_exec)]; %#ok<AGROW>

        % --- 5) Exp 6C-2 (pure rear-axle -50% drop [6.0, 6.3] s) ---
        e6c = proto.experiments.exp06c_axle_pothole_drop;
        c6c = e6c.cases(2); % 6C_rear_axle_drop
        rw = double(c6c.rear_drop_s(:)).';
        sim_6c = run_closed_loop_sim(x5_g, C.fn, C.st, params, struct( ...
            'T_sim', T_sim, 'R_star', R_g, 'u_init', u_g, 'warmup_calls', 2, ...
            'mu_axle_patch', struct('front_drop_s', [], 'rear_drop_s', rw, ...
                                    'mu_scale_drop_f', 1.0, 'mu_scale_drop_r', double(c6c.mu_scale_drop_r), ...
                                    'mu_scale_nominal', double(e6c.mu_scale_nominal))));
        m6c = evaluate_run(sim_6c, eq_g, params, proto, struct( ...
            'controller_id', C.name, 'experiment_id', 'exp08_6c', ...
            'case_id', char(c6c.id), 't_ref_s', rw(1), 'solver_backend', C.backend));
        all_ms = [all_ms; sim_6c.step_compute_ms(1:sim_6c.n_ctrl_exec)]; %#ok<AGROW>

        % Consolidate controller metrics at this radius
        rec_4b_p = m4b_list{1}.recovery_and_survival.recovered;
        rec_4b_m = m4b_list{2}.recovery_and_survival.recovered;
        t_4b_p   = m4b_list{1}.recovery_and_survival.T_rec_s;
        t_4b_m   = m4b_list{2}.recovery_and_survival.T_rec_s;
        rec_b1   = m5b_list{1}.recovery_and_survival.recovered;
        rec_b2   = m5b_list{2}.recovery_and_survival.recovered;
        t_b1     = m5b_list{1}.recovery_and_survival.T_rec_s;
        t_b2     = m5b_list{2}.recovery_and_survival.T_rec_s;
        er_b1    = m5b_list{1}.path_tracking.e_r_max_abs_m;
        er_b2    = m5b_list{2}.path_tracking.e_r_max_abs_m;
        rec_6b   = m6b.recovery_and_survival.recovered;
        t_6b     = m6b.recovery_and_survival.T_rec_s;
        er_6b    = m6b.path_tracking.e_r_max_abs_m;
        rec_6c   = m6c.recovery_and_survival.recovered;
        t_6c     = m6c.recovery_and_survival.T_rec_s;
        er_6c    = m6c.path_tracking.e_r_max_abs_m;

        total_rec = m4a_rec + double(rec_4b_p) + double(rec_4b_m) + ...
                    double(rec_b1) + double(rec_b2) + double(rec_6b) + double(rec_6c);

        fprintf('    4A: %d/4 (max eb=%.4fd, er=%.4fm) | 4B: +3m=%.2fs(%d) -3m=%.2fs(%d)\n', ...
            m4a_rec, m4a_max_eb, m4a_max_er, t_4b_p, rec_4b_p, t_4b_m, rec_4b_m);
        fprintf('    5B: B1=%.2fs/%.2fm(%d) B2=%.2fs/%.2fm(%d) | 6B: %.2fs/%.2fm(%d) | 6C-2: %.2fs/%.2fm(%d) | Total=%d/10 (mean=%.3fms)\n', ...
            t_b1, er_b1, rec_b1, t_b2, er_b2, rec_b2, t_6b, er_6b, rec_6b, t_6c, er_6c, rec_6c, total_rec, mean(all_ms));

        cs = struct();
        cs.controller_id = C.name;
        cs.total_recovered_out_of_10 = total_rec;
        cs.exp4a_recovered = m4a_rec;
        cs.exp4a_max_beta_rmse_deg = m4a_max_eb;
        cs.exp4a_max_er_rmse_m = m4a_max_er;
        cs.exp4b_p3m_recovered = logical(rec_4b_p);
        cs.exp4b_p3m_T_rec_s = t_4b_p;
        cs.exp4b_m3m_recovered = logical(rec_4b_m);
        cs.exp4b_m3m_T_rec_s = t_4b_m;
        cs.exp5b_b1_recovered = logical(rec_b1);
        cs.exp5b_b1_T_rec_s = t_b1;
        cs.exp5b_b1_max_er_m = er_b1;
        cs.exp5b_b2_recovered = logical(rec_b2);
        cs.exp5b_b2_T_rec_s = t_b2;
        cs.exp5b_b2_max_er_m = er_b2;
        cs.exp6b_recovered = logical(rec_6b);
        cs.exp6b_T_rec_s = t_6b;
        cs.exp6b_max_er_m = er_6b;
        cs.exp6c2_recovered = logical(rec_6c);
        cs.exp6c2_T_rec_s = t_6c;
        cs.exp6c2_max_er_m = er_6c;
        cs.step_time_mean_ms = mean(all_ms);
        cs.step_time_p95_ms = base_percentile(all_ms, 95.0);
        cs.exp4a_cases = [m4a_list{:}];
        cs.exp4b_cases = [m4b_list{:}];
        cs.exp5b_cases = [m5b_list{:}];
        cs.exp6b_case  = m6b;
        cs.exp6c2_case = m6c;

        rad_res.controllers.(C.field) = cs;
        csv_rows{end+1} = struct( ... %#ok<AGROW>
            'R_m', R_g, 'V_m_s', V_g, 'controller', C.name, 'total_rec_10', total_rec, ...
            'e4a_rec', m4a_rec, 'e4a_max_eb_deg', m4a_max_eb, 'e4a_max_er_m', m4a_max_er, ...
            'e4b_p3_Trec', t_4b_p, 'e4b_m3_Trec', t_4b_m, ...
            'e5b_b1_Trec', t_b1, 'e5b_b1_er', er_b1, 'e5b_b2_Trec', t_b2, 'e5b_b2_er', er_b2, ...
            'e6b_Trec', t_6b, 'e6b_er', er_6b, 'e6c2_Trec', t_6c, 'e6c2_er', er_6c, ...
            'mean_ms', mean(all_ms));
    end

    summary.radii.(rk) = rad_res;
end

% Save summary JSON
sum_path = fullfile(out_dir, 'exp08_radius_generalization_summary.json');
write_json(sum_path, summary);

% Save flat CSV table
csv_path = fullfile(out_dir, 'exp08_radius_generalization_table.csv');
write_summary_csv(csv_path, csv_rows);

% Save IEEE LaTeX Table IV
tex_path = fullfile(tbl_dir, 'table4_radius_generalization.tex');
write_latex_table4(tex_path, summary);

fprintf('\nSaved:\n  %s\n  %s\n  %s\n', sum_path, csv_path, tex_path);
end

function write_summary_csv(path, rows)
fid = fopen(path, 'w');
assert(fid > 0);
c = onCleanup(@() fclose(fid));
fprintf(fid, 'R_m,V_m_s,controller,total_rec_10,exp4a_rec_4,exp4a_max_beta_rmse_deg,exp4a_max_er_rmse_m,exp4b_p3m_Trec_s,exp4b_m3m_Trec_s,exp5b_b1_Trec_s,exp5b_b1_max_er_m,exp5b_b2_Trec_s,exp5b_b2_max_er_m,exp6b_Trec_s,exp6b_max_er_m,exp6c2_Trec_s,exp6c2_max_er_m,step_mean_ms\n');
for i = 1:numel(rows)
    r = rows{i};
    fprintf(fid, '%.1f,%.2f,%s,%d,%d,%.4f,%.4f,%s,%s,%s,%.3f,%s,%.3f,%s,%.3f,%s,%.3f,%.4f\n', ...
        r.R_m, r.V_m_s, r.controller, r.total_rec_10, r.e4a_rec, r.e4a_max_eb_deg, r.e4a_max_er_m, ...
        fmt_nan(r.e4b_p3_Trec), fmt_nan(r.e4b_m3_Trec), fmt_nan(r.e5b_b1_Trec), r.e5b_b1_er, ...
        fmt_nan(r.e5b_b2_Trec), r.e5b_b2_er, fmt_nan(r.e6b_Trec), r.e6b_er, ...
        fmt_nan(r.e6c2_Trec), r.e6c2_er, r.mean_ms);
end
end

function write_latex_table4(path, summary)
fid = fopen(path, 'w');
assert(fid > 0);
c = onCleanup(@() fclose(fid));
fprintf(fid, '%% Auto-generated by experiments/exp08_generalization/run_exp08_radius_gen.m\n');
fprintf(fid, '\\begin{table*}[t]\n\\centering\n');
fprintf(fid, '\\caption{Cross-Radius Generalization at Matched Centripetal Acceleration ($a_c = 9.00\\,\\mathrm{m/s}^2$; \\texttt{RL-DR-Hist} Evaluated with Frozen $R^*=25\\,\\mathrm{m}$ Weights Given Pre-Solved Equilibrium Reference $(x_5^*, u^*)$).}\n');
fprintf(fid, '\\label{tab:radius_generalization}\n');
fprintf(fid, '\\renewcommand{\\arraystretch}{1.12}\n\\setlength{\\tabcolsep}{4.5pt}\n');
fprintf(fid, '\\begin{tabular}{@{}llcccccc@{}}\n\\toprule\n');
fprintf(fid, '\\textbf{Radius / Speed} & \\textbf{Controller} & \\textbf{Pass} & \\textbf{4A Max $e_r$ [m]} & \\textbf{4B $+3/-3\\,$m $T_{\\mathrm{rec}}$ [s]} & \\textbf{5B B1/B2 $T_{\\mathrm{rec}}$ [s]} & \\textbf{6B Patch $T_{\\mathrm{rec}}$ [s]} & \\textbf{6C-2 Rear $T_{\\mathrm{rec}}$ [s]} \\\\\n\\midrule\n');
rks = {'R_20_m', 'R_30_m'};
rlabels = {'$R^*=20\,$m, $V^*=13.42\,$m/s', '$R^*=30\,$m, $V^*=16.43\,$m/s'};
fields = {'LQR_5D', 'Linear_MPC', 'NMPC', 'RL_DR_Hist'};
dnames = {'LQR-5D', 'Linear MPC', 'NMPC', 'RL-DR-Hist (Zero-Shot)'};
for ir = 1:2
    rr = summary.radii.(rks{ir});
    for ic = 1:4
        cs = rr.controllers.(fields{ic});
        if ic == 1
            rlab = sprintf('\\multirow{4}{*}{%s}', rlabels{ir});
        else
            rlab = '';
        end
        fprintf(fid, '%s & %s & %d/10 & %.4f & %s / %s & %s / %s & %s & %s \\\\\n', ...
            rlab, dnames{ic}, cs.total_recovered_out_of_10, cs.exp4a_max_er_rmse_m, ...
            fmt_tex(cs.exp4b_p3m_T_rec_s), fmt_tex(cs.exp4b_m3m_T_rec_s), ...
            fmt_tex(cs.exp5b_b1_T_rec_s), fmt_tex(cs.exp5b_b2_T_rec_s), ...
            fmt_tex(cs.exp6b_T_rec_s), fmt_tex(cs.exp6c2_T_rec_s));
    end
    if ir == 1, fprintf(fid, '\\midrule\n'); end
end
fprintf(fid, '\\bottomrule\n\\end{tabular}\n\\end{table*}\n');
end

function s = fmt_nan(v)
if isfinite(v), s = sprintf('%.2f', v); else, s = 'NaN'; end
end

function s = fmt_tex(v)
if isfinite(v), s = sprintf('%.2f', v); else, s = 'Fail'; end
end

function write_json(path, data)
fid = fopen(path, 'w');
assert(fid > 0);
c = onCleanup(@() fclose(fid));
fwrite(fid, jsonencode(data, 'PrettyPrint', true), 'char');
end

function q = base_percentile(x, p)
s = sort(x(:));
n = numel(s);
if n == 1, q = s(1); return; end
pos = 1.0 + (n - 1.0) * (p / 100.0);
lo = floor(pos); hi = ceil(pos);
if lo == hi, q = s(lo); else, q = s(lo) + (pos - lo) * (s(hi) - s(lo)); end
end
