function summary = run_exp10_sensing_delay(opts)
%RUN_EXP10_SENSING_DELAY Measurement-noise and actuation-delay robustness benchmark.
%
%   summary = run_exp10_sensing_delay()
%   summary = run_exp10_sensing_delay(struct('preset', 'quick'))
%   summary = run_exp10_sensing_delay(struct('controllers', {{'LQR-5D','NMPC'}}, 'num_seeds', 5))
%
% Wraps each controller with eval/wrap_sensing_delay.m and re-runs selected
% Protocol v1.4 cases. The plant, actuator limits, termination/recovery rules
% and metrics are unchanged; noise only affects what the controller SEES.
%
% Design (config/exp10_sensing_delay.json):
%   controllers x cases x noise multiplier x delay steps x compensation x seeds
%   - noise multiplier 0 is deterministic -> 1 run
%   - compensation is only varied when delay_steps > 0
%   - seeds are shared across controllers (common random numbers)
%
% Options (all optional; override the JSON):
%   opts.preset             - 'baseline' (default) | 'quick' | 'full'
%   opts.controllers        - cellstr, e.g. {'LQR-5D','Linear-MPC','NMPC','RL-DR-Hist'}
%   opts.cases              - cellstr from {'4B_outer_p3m','4B_inner_m3m',
%                             'B1_spin_aggravate','B2_drift_knockout','6A_mu_085',
%                             '6A_mu_070','6A_mu_115','6B_mu_drop_070'}
%   opts.noise_multipliers  - numeric vector
%   opts.delay_steps        - numeric vector of nonnegative integers
%   opts.compensation_modes - logical vector
%   opts.num_seeds          - integer
%   opts.save_timeseries    - save 30-column CSV + metrics JSON for the first seed of
%                             every configuration (default false)
%   opts.out_dir            - output folder (default results/exp10_sensing_delay)
%
% Outputs in out_dir:
%   exp10_runs.csv          - one row per closed-loop run
%   exp10_summary.csv/.json - aggregated per (controller, case, noise, delay, compensation)

if nargin < 1 || isempty(opts)
    opts = struct();
end

root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(root, 'config'), fullfile(root, 'models'), ...
    fullfile(root, 'controllers'), fullfile(root, 'controllers', 'generated'), ...
    fullfile(root, 'eval'));

params  = load_vehicle_params(fullfile(root, 'config', 'vehicle_params.json'));
proto   = jsondecode(fileread(fullfile(root, 'config', 'test_protocol.json')));
eq_spec = jsondecode(fileread(fullfile(root, 'config', 'equilibrium_spec.json')));
cfg10   = jsondecode(fileread(fullfile(root, 'config', 'exp10_sensing_delay.json')));

% ---- Resolve design (JSON -> preset -> explicit overrides) ----------------
design = struct( ...
    'controllers', {cellstr(cfg10.controllers(:)')}, ...
    'cases', {cellstr(cfg10.cases(:)')}, ...
    'noise_multipliers', double(cfg10.noise_multipliers(:)'), ...
    'delay_steps', double(cfg10.delay_steps(:)'), ...
    'compensation_modes', logical(cfg10.compensation_modes(:)'), ...
    'num_seeds', double(cfg10.num_seeds));
preset = validatestring(get_opt(opts, 'preset', 'baseline'), {'baseline','quick','full'});
if strcmp(preset, 'baseline')
    design.noise_multipliers = 0;
    design.delay_steps = 0;
    design.compensation_modes = false;
    design.num_seeds = 1;
elseif strcmp(preset, 'quick')
    q = cfg10.quick_preset;
    design.noise_multipliers = double(q.noise_multipliers(:)');
    design.delay_steps = double(q.delay_steps(:)');
    design.compensation_modes = logical(q.compensation_modes(:)');
    design.num_seeds = double(q.num_seeds);
    design.cases = cellstr(q.cases(:)');
end
fn_over = {'controllers', 'cases', 'noise_multipliers', 'delay_steps', ...
    'compensation_modes', 'num_seeds'};
for i = 1:numel(fn_over)
    if isfield(opts, fn_over{i}) && ~isempty(opts.(fn_over{i}))
        assert(~strcmp(preset, 'baseline'), 'Baseline uses the fixed 16-case matrix.');
        v = opts.(fn_over{i});
        if ischar(v)
            v = {v};
        end
        design.(fn_over{i}) = v;
    end
end
seed_base = double(cfg10.seed_base);
save_ts = logical(get_opt(opts, 'save_timeseries', false));
parent = get_opt(opts, 'out_dir', fullfile(root, 'results', 'exp10_sensing_delay'));
stamp = char(datetime('now','TimeZone','UTC','Format','yyyyMMdd''T''HHmmss''Z'''));
run_id = sprintf('%s_%s_%s', stamp, preset, char(java.util.UUID.randomUUID()));
out_dir = fullfile(parent, run_id);
[ok,msg] = mkdir(out_dir);
assert(ok && isempty(msg), 'Could not create a new run directory: %s', msg);
fprintf('Run directory: %s\n', out_dir);
[status, head] = system(sprintf('git -C "%s" rev-parse HEAD',root));
assert(status == 0, 'Cannot identify source revision.');
metadata = struct('run_id',run_id,'preset',preset,'source_head',strtrim(head), ...
    'matlab_version',version,'protocol_version',proto.version,'design',design, ...
    'experiment_config',cfg10,'simulation',proto.simulation,'equilibrium',eq_spec.nominal.drift);
writelines(jsonencode(metadata,'PrettyPrint',true),fullfile(out_dir,'metadata.json'));

ref1 = cfg10.noise_reference_1x;
noise_1x = [ref1.std_vx_m_s; ref1.std_vy_m_s; ref1.std_r_rad_s; ...
            ref1.std_e_r_m; ref1.std_e_chi_rad];

eq_d = eq_spec.nominal.drift;
x5_star = double(eq_d.x5_star(:));
u_star  = double(eq_d.u_star(:));
V_star  = double(eq_d.V_m_s);
R_star  = double(eq_d.R_m);
beta_star = double(eq_d.beta_rad);
r_star  = double(eq_d.r_star);
Ts      = double(proto.simulation.Ts_ctrl);
T_sim   = double(proto.simulation.T_sim);

% ---- Run count estimate ----------------------------------------------------
n_cfg_runs = 0;
for m = design.noise_multipliers
    ns = n_seeds_for(m, design.num_seeds);
    for d = design.delay_steps
        n_cfg_runs = n_cfg_runs + ns * numel(comp_modes_for(d, design.compensation_modes));
    end
end
n_total = n_cfg_runs * numel(design.cases) * numel(design.controllers);
fprintf('\n=== Exp 10: sensing noise & actuation delay ===\n');
fprintf('Controllers: %s\nCases: %s\n', strjoin(design.controllers, ', '), strjoin(design.cases, ', '));
fprintf('Noise x: %s | delay steps: %s | seeds: %d | total runs: %d\n', ...
    mat2str(design.noise_multipliers), mat2str(design.delay_steps), design.num_seeds, n_total);

rows = struct([]);
t_start = tic;
run_idx = 0;

for ic = 1:numel(design.controllers)
    cname = design.controllers{ic};
    [fn, st0, backend] = make_controller(cname, root);
    audited = strcmp(preset,'full') && strcmp(cname,'NMPC');
    if audited
        alternate = nmpc_controller(struct('qp_opts',struct('solver_backend','mathworks_toolbox')));
    end

    % JIT warm-up outside the timed runs (acts on copies of the state)
    cs = st0;
    for w = 1:5
        [~, cs, ~] = fn(x5_star + [0.1; -0.1; 0.05; 0.2; 0.02], u_star, 0.0, cs);
    end

    for icase = 1:numel(design.cases)
        cs_def = build_case(design.cases{icase});
        for m = design.noise_multipliers
            for d = design.delay_steps
                for comp = comp_modes_for(d, design.compensation_modes)
                    for s = 1:n_seeds_for(m, design.num_seeds)
                        seed = seed_base + s;
                        tag = sprintf('%s_n%g_d%d_c%d_s%d', cs_def.id, m, d, comp, seed);
                        prefix = [cname '_' tag];
                        metric_file = fullfile(out_dir,[prefix '_metrics.json']);
                        row_file = fullfile(out_dir,[prefix '_row.json']);
                        previous = get_opt(opts,'previous_dirs',{});
                        row = [];
                        for prior = previous
                            old_metric = fullfile(prior{1},[prefix '_metrics.json']);
                            if ~isfile(old_metric), continue; end
                            old_row = fullfile(prior{1},[prefix '_row.json']);
                            old_warning = fullfile(prior{1},[tag '_warnings.csv']);
                            if isfile(old_row)
                                row = jsondecode(fileread(old_row));
                                for field = fieldnames(row)'
                                    if isempty(row.(field{1})), row.(field{1})=NaN; end
                                end
                            elseif ~isfile(old_warning)
                                met = jsondecode(fileread(old_metric));
                                row = make_row(cname,cs_def.id,m,d,comp,seed,met,Ts);
                                rs = met.recovery_and_survival;
                                row.end_s = T_sim;
                                if rs.terminated_early, row.end_s = rs.termination_time_s; end
                                audit = empty_audit(audited);
                                for field = fieldnames(audit)'
                                    row.(field{1}) = audit.(field{1});
                                end
                            end
                            if ~isempty(row)
                                copyfile(old_metric,metric_file);
                                if isfile(old_warning), copyfile(old_warning,fullfile(out_dir,[tag '_warnings.csv'])); end
                                break
                            end
                        end
                        if isempty(row)
                            w_opts = struct('noise_std', m * noise_1x, 'noise_seed', seed, ...
                                'delay_steps', d, 'compensate', comp, 'u_init', u_star, ...
                                'Ts', Ts, 'R_star', R_star, 'params', params, ...
                                'max_steps', round(T_sim / Ts) + 50);


                            sim_opts = cs_def.sim_opts;
                            sim_opts.T_sim = T_sim;
                            sim_opts.R_star = R_star;
                            sim_opts.u_init = u_star;
                            sim_opts.warmup_calls = 2;


                            e_opts = struct('controller_id', cname, 'experiment_id', 'exp10', ...
                                'case_id', tag, 'seed', seed, 'solver_backend', backend, 't_ref_s', cs_def.t_ref);
                            if audited
                                [sim,audit] = exp10_audited_nmpc(fn,alternate,st0,w_opts,cs_def.x0,params, ...
                                    sim_opts,out_dir,tag,eq_d,proto,e_opts);
                            else
                                [fw,sw] = wrap_sensing_delay(fn,st0,w_opts);
                                sim = run_closed_loop_sim(cs_def.x0,fw,sw,params,sim_opts);
                            end
                            met = evaluate_run(sim, eq_d, params, proto, e_opts);

                            if save_ts && s == 1
                                save_run_outputs(sim, met, fullfile(out_dir, 'timeseries'), ...
                                    sprintf('%s_%s', cname, tag));
                            end

                            row = make_row(cname, cs_def.id, m, d, comp, seed, met, Ts);
                            if strcmp(preset,'full')
                                row.end_s = sim.t(end);
                                writelines(jsonencode(met),metric_file);
                                if ~audited
                                    audit = empty_audit(false);
                                end
                                if ~isempty(audit)
                                    for key = fieldnames(audit)'
                                        row.(key{1}) = audit.(key{1});
                                    end
                                end
                            end
                            if strcmp(preset, 'baseline')
                                row.baseline_match = compare_archive(root,out_dir,cname,cs_def.id,sim,met);
                            end
                        end
                        if strcmp(preset,'full')
                            writelines(jsonencode(row),[row_file '.tmp']);
                            movefile([row_file '.tmp'],row_file);
                        end
                        if isempty(rows)
                            rows = row;
                        else
                            rows(end + 1) = row; %#ok<AGROW>
                        end
                        run_idx = run_idx + 1;
                        if mod(run_idx, 10) == 0 || run_idx == n_total
                            fprintf('  [%d/%d] %s %s | rec=%d T_rec=%.2f | %.0f s elapsed\n', ...
                                run_idx, n_total, cname, tag, row.recovered, row.T_rec_s, toc(t_start));
                        end
                    end
                end
            end
        end
    end
end

write_rows_csv(rows, fullfile(out_dir, 'exp10_runs.csv'));
groups = aggregate(rows);
write_rows_csv(groups, fullfile(out_dir, 'exp10_summary.csv'));

summary = struct();
summary.schema_version = '1.1';
summary.experiment_id = 'exp10';
summary.generated_utc = char(datetime('now','TimeZone','UTC','Format','yyyy-MM-dd''T''HH:mm:ss''Z'''));
summary.run_id = run_id;
summary.design = design;
summary.noise_reference_1x = ref1;
summary.total_runs = numel(rows);
summary.wall_time_s = toc(t_start);
summary.groups = groups;
fid = fopen(fullfile(out_dir, 'exp10_summary.json'), 'w');
fprintf(fid, '%s', jsonencode(summary));
fclose(fid);

if strcmp(preset, 'baseline')
    assert(numel(rows)==16 && all([rows.baseline_match]), ...
        'Historical baseline mismatch. Inspect exp10_runs.csv before proceeding.');
end
print_summary(groups);
fprintf('\nWrote %s\n', out_dir);

    % ---------------------------------------------------------------------
    function c = build_case(id)
        c = struct('id', id, 'x0', x5_star, 'sim_opts', struct('mu_scale', 1.0), 't_ref', 0.0);
        switch id
            case {'4B_outer_p3m', '4B_inner_m3m'}
                cases_4b = proto.experiments.exp04b_radial_recovery.cases;
                k = find(strcmp(arrayfun(@(z) char(z.id), cases_4b, 'UniformOutput', false), id), 1);
                cc = cases_4b(k);
                b0 = beta_star + deg2rad(double(cc.d_beta0_deg));
                c.x0 = [V_star * cos(b0); V_star * sin(b0); r_star + double(cc.d_r0_rad_s); ...
                        double(cc.e_r0_m); deg2rad(double(cc.d_echi0_deg))];
            case {'B1_spin_aggravate', 'B2_drift_knockout'}
                e5 = proto.experiments.exp05b_midrun_impulse;
                k = find(strcmp(arrayfun(@(z) char(z.id), e5.cases, 'UniformOutput', false), id), 1);
                cc = e5.cases(k);
                c.t_ref = double(e5.t_impulse_s);
                c.sim_opts.impulse = struct('t_s', c.t_ref, 'd_beta_rad', double(cc.d_beta_rad), ...
                    'd_r_rad_s', double(cc.d_r_rad_s));
            case {'6A_mu_085', '6A_mu_070', '6A_mu_115'}
                c.sim_opts.mu_scale = str2double(id(end-2:end)) / 100;
            case '6B_mu_drop_070'
                e6 = proto.experiments.exp06b_mu_step_drop;
                c.t_ref = double(e6.t_drop_s(1));
                c.sim_opts = struct('mu_patch', struct('t_start_s', double(e6.t_drop_s(1)), ...
                    't_end_s', double(e6.t_drop_s(2)), 'mu_scale_drop', double(e6.mu_scale_drop), ...
                    'mu_scale_nominal', double(e6.mu_scale_nominal)));
            otherwise
                error('run_exp10:UnknownCase', 'Unknown case id "%s".', id);
        end
    end
end

% =========================================================================
function [fn, st, backend] = make_controller(name, root)
backend = 'base_matlab';
switch name
    case 'LQR-5D'
        [fn, st] = lqr_controller('5d');
    case 'Linear-MPC'
        [fn, st] = linear_mpc(struct());
    case 'NMPC'
        if exist('nmpc_disc_step', 'file') ~= 2 || exist('nmpc_disc_step_jac', 'file') ~= 2
            generate_nmpc_dynamics();
        end
        [fn, st] = nmpc_controller(struct());
    otherwise
        if strncmp(name, 'RL-', 3)
            p = fullfile(root, 'results', 'exp07_rl', 'policies', sprintf('%s_policy.json', name));
            assert(exist(p, 'file') == 2, 'run_exp10:MissingPolicy', 'Missing %s', p);
            [fn, st] = rl_policy_controller(p);
            backend = 'pytorch_exported';
        else
            error('run_exp10:UnknownController', 'Unknown controller "%s".', name);
        end
end
end

function matched = compare_archive(root,out_dir,name,id,sim,met)
controllers = {'LQR-5D','Linear-MPC','NMPC','RL-DR-Hist'};
folders = {'exp04_lqr','exp05_linear_mpc','exp06_nmpc','exp07_rl'};
if strcmp(name,'LQR-5D') && startsWith(id,'B')
    id = ['5B_' id];
end
prefix = [name '_' id];
ref = fullfile(root,'results',folders{strcmp(controllers,name)},prefix);
paths = save_run_outputs(sim,met,fullfile(out_dir,'baseline_evidence'),prefix);
actual = readtable(paths.csv_path);
expected = readtable([ref '_timeseries.csv']);
% Compare at the archived CSV precision. Wall-clock timings vary per run.
actual.step_compute_ms = [];
expected.step_compute_ms = [];
old = jsondecode(fileread([ref '_metrics.json']));
new = jsondecode(fileread(paths.json_path));
matched = isequaln(actual,expected) && ...
    isequaln(old.recovery_and_survival,new.recovery_and_survival) && ...
    isequaln(old.path_tracking,new.path_tracking);
end

function audit = empty_audit(monitored)
n = NaN;
if monitored, n = 0; end
audit = struct('warning_steps',n,'warning_count',n,'alt_survived',NaN, ...
    'alt_recovered',NaN,'alt_T_rec_s',NaN,'alt_end_s',NaN, ...
    'alt_termination','not_applicable','alt_max_delta_deg',NaN, ...
    'alt_max_Fx_N',NaN,'alt_max_er_m',NaN);
end

function n = n_seeds_for(m, num_seeds)
if m == 0
    n = 1;
else
    n = num_seeds;
end
end

function cm = comp_modes_for(d, modes)
if d == 0
    cm = false;
else
    cm = unique(logical(modes(:)'));
end
end

function row = make_row(cname, case_id, m, d, comp, seed, met, Ts)
rs = met.recovery_and_survival;
row = struct();
row.controller = cname;
row.case_id = case_id;
row.noise_mult = m;
row.delay_steps = d;
row.delay_ms = d * Ts * 1000;
row.compensate = double(comp);
row.seed = seed;
row.survived = double(rs.survived);
row.recovered = double(rs.recovered);
row.T_rec_s = num_or_nan(rs.T_rec_s);
row.termination_reason = char(rs.termination_reason);
row.ss_window_complete = double(met.path_tracking.ss_window_complete);
row.ss_sample_count = met.path_tracking.ss_sample_count;
row.ss_e_r_rmse_m = num_or_nan(met.path_tracking.e_r_rmse_m);
row.max_abs_e_r_m = num_or_nan(met.path_tracking.e_r_max_abs_m);
row.ss_beta_rmse_deg = num_or_nan(met.attitude_and_speed_tracking.beta_rmse_deg);
row.ss_r_rmse_rad_s = num_or_nan(met.attitude_and_speed_tracking.r_rmse_rad_s);
row.ss_V_rmse_m_s = num_or_nan(met.attitude_and_speed_tracking.V_rmse_m_s);
row.delta_rate_rms_deg_s = num_or_nan(met.control_effort_and_smoothness.delta_rate_rms_deg_s);
row.Fx_rate_rms_N_s = num_or_nan(met.control_effort_and_smoothness.Fx_r_rate_rms_N_s);
row.step_mean_ms = num_or_nan(met.compute_time.step_time_mean_ms);
row.step_max_ms = num_or_nan(met.compute_time.step_time_max_ms);
row.overrun_ratio = num_or_nan(met.compute_time.overrun_ratio_gt_Ts);
end

function v = num_or_nan(x)
if isempty(x) || ~isnumeric(x) && ~islogical(x)
    v = NaN;
else
    v = double(x(1));
end
end

function groups = aggregate(rows)
keys = arrayfun(@(r) sprintf('%s|%s|%g|%d|%d', r.controller, r.case_id, r.noise_mult, ...
    r.delay_steps, r.compensate), rows, 'UniformOutput', false);
[uk, first_idx] = unique(keys, 'stable');
groups = struct([]);
for g = 1:numel(uk)
    sel = rows(strcmp(keys, uk{g}));
    r0 = rows(first_idx(g));
    rec = [sel.recovered] == 1;
    trec = [sel.T_rec_s];
    gr = struct();
    gr.controller = r0.controller;
    gr.case_id = r0.case_id;
    gr.noise_mult = r0.noise_mult;
    gr.delay_steps = r0.delay_steps;
    gr.delay_ms = r0.delay_ms;
    gr.compensate = r0.compensate;
    gr.n_runs = numel(sel);
    complete = sel(logical([sel.ss_window_complete]));
    gr.n_ss_complete = numel(complete);
    gr.n_ss_partial = sum(~[sel.ss_window_complete] & [sel.ss_sample_count] > 0);
    gr.n_ss_empty = sum([sel.ss_sample_count] == 0);
    gr.n_recovered = sum(rec);
    gr.n_survived = sum([sel.survived]);
    gr.survival_rate = mean([sel.survived]);
    gr.recovery_rate = mean(rec);
    gr.T_rec_median_s = median_or_nan(trec(rec));
    gr.T_rec_max_s = max_or_nan(trec(rec));
    gr.ss_e_r_rmse_mean_m = mean_or_nan([complete.ss_e_r_rmse_m]);
    gr.ss_e_r_rmse_worst_m = max_or_nan([complete.ss_e_r_rmse_m]);
    gr.max_abs_e_r_worst_m = max_or_nan([sel.max_abs_e_r_m]);
    gr.ss_beta_rmse_mean_deg = mean_or_nan([complete.ss_beta_rmse_deg]);
    gr.ss_r_rmse_mean_rad_s = mean_or_nan([complete.ss_r_rmse_rad_s]);
    gr.ss_V_rmse_mean_m_s = mean_or_nan([complete.ss_V_rmse_m_s]);
    gr.delta_rate_rms_mean_deg_s = mean_or_nan([sel.delta_rate_rms_deg_s]);
    gr.Fx_rate_rms_mean_N_s = mean_or_nan([sel.Fx_rate_rms_N_s]);
    gr.step_mean_ms = mean_or_nan([sel.step_mean_ms]);
    gr.step_max_ms = max_or_nan([sel.step_max_ms]);
    if isempty(groups)
        groups = gr;
    else
        groups(end + 1) = gr; %#ok<AGROW>
    end
end
end

function v = mean_or_nan(x)
x = x(isfinite(x));
if isempty(x), v = NaN; else, v = mean(x); end
end
function v = median_or_nan(x)
x = x(isfinite(x));
if isempty(x), v = NaN; else, v = median(x); end
end
function v = max_or_nan(x)
x = x(isfinite(x));
if isempty(x), v = NaN; else, v = max(x); end
end

function write_rows_csv(rows, path)
f = fieldnames(rows);
fid = fopen(path, 'w');
assert(fid > 0, 'run_exp10:WriteFailed', 'Cannot write %s', path);
fprintf(fid, '%s\n', strjoin(f', ','));
for i = 1:numel(rows)
    vals = cell(1, numel(f));
    for j = 1:numel(f)
        v = rows(i).(f{j});
        if ischar(v)
            vals{j} = v;
        elseif isnan(v)
            vals{j} = 'NaN';
        else
            vals{j} = sprintf('%.6g', v);
        end
    end
    fprintf(fid, '%s\n', strjoin(vals, ','));
end
fclose(fid);
end

function print_summary(groups)
fprintf('\n%-11s %-18s %5s %5s %4s %5s %7s %9s %9s\n', 'controller', 'case', 'noise', 'delay', 'comp', ...
    'n', 'rec %', 'T_rec med', 'max|e_r|');
for g = 1:numel(groups)
    gr = groups(g);
    fprintf('%-11s %-18s %5g %3dms %4d %5d %6.0f%% %9.2f %9.3f\n', gr.controller, gr.case_id, ...
        gr.noise_mult, gr.delay_ms, gr.compensate, gr.n_runs, 100 * gr.recovery_rate, ...
        gr.T_rec_median_s, gr.max_abs_e_r_worst_m);
end
end

function val = get_opt(opts, field, default_val)
if isfield(opts, field) && ~isempty(opts.(field))
    val = opts.(field);
else
    val = default_val;
end
end
