function paths = save_run_outputs(sim, metrics, out_dir, prefix)
%SAVE_RUN_OUTPUTS Write standardized 50 Hz time-series CSV and metrics JSON.
%
%   paths = save_run_outputs(sim, metrics, out_dir)
%   paths = save_run_outputs(sim, metrics, out_dir, prefix)
%
% Writes files strictly conforming to config/eval_schema.json (v1.0):
%   - <prefix>_timeseries.csv  (28 columns, UTF-8, comma-delimited, 50 Hz)
%   - <prefix>_metrics.json    (11 metadata fields + 9 metric groups)
%
% Inputs:
%   sim     - Output struct from run_closed_loop_sim()
%   metrics - Output struct from evaluate_run()
%   out_dir - Target directory (created if it does not exist)
%   prefix  - Optional filename prefix (default: '<controller_id>_<case_id>')
%
% Output:
%   paths   - Struct with fields .csv_path and .json_path

if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

if nargin < 4 || isempty(prefix)
    cid = sanitize_token(metrics.controller_id);
    case_id = sanitize_token(metrics.case_id);
    prefix = sprintf('%s_%s', cid, case_id);
end

csv_path = fullfile(out_dir, sprintf('%s_timeseries.csv', prefix));
json_path = fullfile(out_dir, sprintf('%s_metrics.json', prefix));

% Write standardized 28-column time-series CSV
write_schema_csv(csv_path, sim);

% Write pretty-printed metrics JSON
json_str = jsonencode(metrics, 'PrettyPrint', true);
fid = fopen(json_path, 'w');
assert(fid > 0, 'save_run_outputs:OpenFailed', ...
    'Cannot open metrics JSON for writing: %s', json_path);
c_json = onCleanup(@() fclose(fid));
fwrite(fid, json_str, 'char');
clear c_json;

paths = struct('csv_path', csv_path, 'json_path', json_path);
end

function write_schema_csv(csv_path, sim)
fid = fopen(csv_path, 'w');
assert(fid > 0, 'save_run_outputs:OpenFailed', ...
    'Cannot open timeseries CSV for writing: %s', csv_path);
c = onCleanup(@() fclose(fid));

% Exact 30 columns from config/eval_schema.json (v1.1: includes mu_scale_f, mu_scale_r)
header = [ ...
    't_s,vx_m_s,vy_m_s,r_rad_s,V_m_s,beta_rad,beta_deg,' ...
    'X_m,Y_m,psi_rad,e_r_m,e_chi_rad,e_chi_deg,' ...
    'delta_cmd_rad,delta_applied_rad,Fx_r_cmd_N,Fx_r_applied_N,Fx_r_eff_N,' ...
    'alpha_f_rad,alpha_r_rad,Fy_f_N,Fy_r_N,Fy_r_cap_N,mu_scale,mu_scale_f,mu_scale_r,' ...
    'alpha_f_out_of_domain,alpha_r_out_of_domain,solver_status,step_compute_ms'];
fprintf(fid, '%s\n', header);

n = numel(sim.t);
e_chi_wrapped = polar_error_kinematics('wrap_angle', sim.e_chi(:));
e_chi_deg = rad2deg(e_chi_wrapped);
beta_deg = rad2deg(sim.beta(:));
if isfield(sim, 'mu_scale_f') && numel(sim.mu_scale_f) == n
    mu_f_col = sim.mu_scale_f(:);
else
    mu_f_col = sim.mu_scale(:);
end
if isfield(sim, 'mu_scale_r') && numel(sim.mu_scale_r) == n
    mu_r_col = sim.mu_scale_r(:);
else
    mu_r_col = sim.mu_scale(:);
end

fmt = ['%.6f,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,' ...
       '%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,' ...
       '%.10g,%.10g,%.10g,%.10g,%.10g,' ...
       '%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,' ...
       '%d,%d,%d,%.6f\n'];

for i = 1:n
    fprintf(fid, fmt, ...
        sim.t(i), sim.vx(i), sim.vy(i), sim.r(i), sim.V(i), sim.beta(i), beta_deg(i), ...
        sim.X(i), sim.Y(i), sim.psi(i), sim.e_r(i), e_chi_wrapped(i), e_chi_deg(i), ...
        sim.delta_cmd_rad(i), sim.delta_applied_rad(i), ...
        sim.Fx_r_cmd_N(i), sim.Fx_r_applied_N(i), sim.Fx_r_eff_N(i), ...
        sim.alpha_f(i), sim.alpha_r(i), sim.Fy_f(i), sim.Fy_r(i), sim.Fy_r_cap(i), ...
        sim.mu_scale(i), mu_f_col(i), mu_r_col(i), ...
        int32(sim.alpha_f_out_of_domain(i)), int32(sim.alpha_r_out_of_domain(i)), ...
        int32(sim.solver_status(i)), sim.step_compute_ms(i));
end
end

function tok = sanitize_token(str_in)
tok = regexprep(char(str_in), '[^A-Za-z0-9_-]', '_');
if isempty(tok)
    tok = 'run';
end
end
