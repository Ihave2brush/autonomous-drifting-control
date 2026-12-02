function gen_info = generate_nmpc_dynamics(opts)
%GENERATE_NMPC_DYNAMICS Offline Symbolic Math Toolbox code generator for 5D NMPC.
%
%   gen_info = generate_nmpc_dynamics()
%   gen_info = generate_nmpc_dynamics(opts)
%
% Uses Symbolic Math Toolbox offline to derive exact analytical continuous-time
% 5D vehicle + polar-error dynamics and exact first-order Jacobians (A_ct, B_ct)
% from frozen config/vehicle_params.json (v1.0, Option B tires, mu_scale=1.0),
% then emits fast pure-numeric MATLAB functions into controllers/generated/:
%   1) controllers/generated/nmpc_ct_dyn_gen.m       - dx = f_ct(x, u, R_star)
%   2) controllers/generated/nmpc_ct_dyn_jac_gen.m   - [dx, Ac, Bc] = f_ct_jac(x, u, R_star)
%   3) controllers/generated/nmpc_disc_step.m        - 4-substep RK4 discrete map f_disc(x, u, Ts, R_star)
%   4) controllers/generated/nmpc_disc_step_jac.m    - exact variational 4-substep RK4 [x_next, Ad, Bd]
%
% Online control loops call ONLY the generated pure-numeric files (zero sym/subs).
%
% Options (optional struct):
%   opts.params_path - path to config/vehicle_params.json
%   opts.out_dir     - output directory (default: controllers/generated)
%   opts.n_substeps  - RK4 substeps per Ts (default: 4; matches 10-substep plant < 3e-7 even at |beta|>35 deg)
%   opts.verbose     - print verification summary (default: true)

if nargin < 1 || isempty(opts)
    opts = struct();
end

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'config'), fullfile(root, 'models'));

params_path = get_opt(opts, 'params_path', fullfile(root, 'config', 'vehicle_params.json'));
out_dir     = get_opt(opts, 'out_dir', fullfile(root, 'controllers', 'generated'));
n_substeps  = round(double(get_opt(opts, 'n_substeps', 4)));
verbose     = logical(get_opt(opts, 'verbose', true));

assert(n_substeps >= 1, 'generate_nmpc_dynamics:InvalidSubsteps', ...
    'n_substeps must be a positive integer.');

if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

params = load_vehicle_params(params_path);

% Frozen Option B physical constants (nominal mu_scale = 1.0)
m   = params.m;
Iz  = params.Iz;
lf  = params.lf;
lr  = params.lr;
D_f = params.front.mu_nom * params.Fz_f;
Bf  = params.front.B;
Cf  = params.front.C;
Ef  = params.front.E;
q_r = params.rear.mu_nom * params.Fz_r;
Br  = params.rear.B;
Cr  = params.rear.C;
Er  = params.rear.E;

% -------------------------------------------------------------------------
% 1. Define exact 5D symbolic continuous-time dynamics
%    State: x = [vx; vy; r; e_r; e_chi]
%    Input: u = [delta; Fx_r]
% -------------------------------------------------------------------------
syms vx vy r e_r e_chi delta Fx_r R_star real

x_sym = [vx; vy; r; e_r; e_chi];
u_sym = [delta; Fx_r];

cd = cos(delta);
sd = sin(delta);

% Exact atan2 slip angles matching models/vehicle_dynamics.m
vxf_t =  vx * cd + (vy + lf * r) * sd;
vyf_t = -vx * sd + (vy + lf * r) * cd;
alpha_f = -atan2(vyf_t, vxf_t);
alpha_r = -atan2(vy - lr * r, vx);

% Front axle pure lateral Pacejka (passive front axle, Fx_f = 0)
zf = Bf * alpha_f;
Fy_f = D_f * sin(Cf * atan(zf - Ef * (zf - atan(zf))));

% Rear axle friction-circle lateral capacity & combined-slip Pacejka
% Note: inside [0, 8500 N], q_r^2 - Fx_r^2 >= 1.236e7 >> eps_F^2 = 2.115e5,
% so sqrt(q_r^2 - Fx_r^2) is strictly C^inf and identical to vehicle_tire_axle.m.
Fy_r_cap = sqrt(q_r^2 - Fx_r^2);
zr = Br * alpha_r;
Fy_r = Fy_r_cap * sin(Cr * atan(zr - Er * (zr - atan(zr))));

% Rotate passive front axle lateral force into body frame
Fx_f_body = -Fy_f * sd;
Fy_f_body =  Fy_f * cd;

% 3-DOF body dynamics
dvx = (Fx_f_body + Fx_r) / m + r * vy;
dvy = (Fy_f_body + Fy_r) / m - r * vx;
dr  = (lf * Fy_f_body - lr * Fy_r) / Iz;

% Exact polar error kinematics matching models/polar_error_kinematics.m
V2 = vx^2 + vy^2;
V  = sqrt(V2);
dbeta = (vx * dvy - vy * dvx) / V2;
de_r   = -V * sin(e_chi);
de_chi =  r + dbeta - (V * cos(e_chi)) / (R_star + e_r);

f_ct = [dvx; dvy; dr; de_r; de_chi];

% Exact analytical first-order Jacobians
if verbose
    fprintf('Generating symbolic 5D dynamics and exact analytical Jacobians...\n');
end
t_gen = tic;
Ac_sym = jacobian(f_ct, x_sym);
Bc_sym = jacobian(f_ct, u_sym);

% -------------------------------------------------------------------------
% 2. Emit CSE-optimized pure-numeric MATLAB files via matlabFunction
% -------------------------------------------------------------------------
ct_dyn_path = fullfile(out_dir, 'nmpc_ct_dyn_gen.m');
ct_jac_path = fullfile(out_dir, 'nmpc_ct_dyn_jac_gen.m');

matlabFunction(f_ct, ...
    'File', ct_dyn_path, ...
    'Vars', {x_sym, u_sym, R_star}, ...
    'Outputs', {'dx'}, ...
    'Optimize', true);

matlabFunction(f_ct, Ac_sym, Bc_sym, ...
    'File', ct_jac_path, ...
    'Vars', {x_sym, u_sym, R_star}, ...
    'Outputs', {'dx', 'Ac', 'Bc'}, ...
    'Optimize', true);

% -------------------------------------------------------------------------
% 3. Emit pure-numeric 2-substep RK4 & exact variational RK4 wrappers
%    Safe clamp on |Fx_r| <= 0.99 * q_r protects sqrt(q_r^2 - Fx_r^2) if
%    line search or FD probes outside [0, 8500 N], while remaining exact
%    and C^inf across the entire actuator range [0, 8500 N] and boundaries.
% -------------------------------------------------------------------------
Fx_safe_lim = 0.99 * q_r;
disc_step_path     = fullfile(out_dir, 'nmpc_disc_step.m');
disc_step_jac_path = fullfile(out_dir, 'nmpc_disc_step_jac.m');

write_disc_step_wrapper(disc_step_path, n_substeps, Fx_safe_lim, params.version);
write_disc_step_jac_wrapper(disc_step_jac_path, n_substeps, Fx_safe_lim, params.version);

rehash;
gen_time_s = toc(t_gen);

% -------------------------------------------------------------------------
% 4. Verify zero symbolic calls inside generated files
% -------------------------------------------------------------------------
gen_files = {ct_dyn_path, ct_jac_path, disc_step_path, disc_step_jac_path};
for i = 1:numel(gen_files)
    txt = fileread(gen_files{i});
    assert(isempty(regexp(txt, '\<(syms|sym|subs)\>', 'once')), ...
        'generate_nmpc_dynamics:SymbolicLeak', ...
        'Generated file %s unexpectedly references symbolic functions!', gen_files{i});
end

gen_info = struct( ...
    'vehicle_params_version', char(params.version), ...
    'n_substeps', n_substeps, ...
    'q_r_N', q_r, ...
    'Fx_safe_lim_N', Fx_safe_lim, ...
    'generation_time_s', gen_time_s, ...
    'files', struct( ...
        'ct_dyn', ct_dyn_path, ...
        'ct_dyn_jac', ct_jac_path, ...
        'disc_step', disc_step_path, ...
        'disc_step_jac', disc_step_jac_path));

if verbose
    fprintf('Generated 4 pure-numeric files in %.2f s under %s (n_substeps=%d).\n', ...
        gen_time_s, out_dir, n_substeps);
end
end

% =========================================================================
% Wrapper Code Writers
% =========================================================================
function write_disc_step_wrapper(file_path, n_sub, Fx_safe_lim, params_ver)
fid = fopen(file_path, 'w');
assert(fid > 0, 'generate_nmpc_dynamics:OpenFailed', 'Cannot open %s', file_path);
c = onCleanup(@() fclose(fid));

fprintf(fid, 'function x_next = nmpc_disc_step(x, u, Ts, R_star)\n');
fprintf(fid, '%%NMPC_DISC_STEP Pure-numeric %d-substep RK4 discrete step for 5D NMPC.\n', n_sub);
fprintf(fid, '%% Auto-generated by controllers/generate_nmpc_dynamics.m (vehicle_params v%s).\n', params_ver);
fprintf(fid, '%% Zero symbolic calls; safe friction-circle guard at |Fx_r| <= %.6f N.\n', Fx_safe_lim);
fprintf(fid, 'if nargin < 3 || isempty(Ts), Ts = 0.02; end\n');
fprintf(fid, 'if nargin < 4 || isempty(R_star), R_star = 25.0; end\n\n');
fprintf(fid, 'u_safe = u;\n');
fprintf(fid, 'Fx_lim = %.15g;\n', Fx_safe_lim);
fprintf(fid, 'if u_safe(2) > Fx_lim\n');
fprintf(fid, '    u_safe(2) = Fx_lim;\n');
fprintf(fid, 'elseif u_safe(2) < -Fx_lim\n');
fprintf(fid, '    u_safe(2) = -Fx_lim;\n');
fprintf(fid, 'end\n\n');
fprintf(fid, 'h = Ts / %d.0;\n', n_sub);
fprintf(fid, 'half_h = 0.5 * h;\n');
fprintf(fid, 'sixth_h = h / 6.0;\n');
fprintf(fid, 'xk = x;\n');
fprintf(fid, 'for s = 1:%d\n', n_sub);
fprintf(fid, '    k1 = nmpc_ct_dyn_gen(xk, u_safe, R_star);\n');
fprintf(fid, '    k2 = nmpc_ct_dyn_gen(xk + half_h * k1, u_safe, R_star);\n');
fprintf(fid, '    k3 = nmpc_ct_dyn_gen(xk + half_h * k2, u_safe, R_star);\n');
fprintf(fid, '    k4 = nmpc_ct_dyn_gen(xk + h * k3, u_safe, R_star);\n');
fprintf(fid, '    xk = xk + sixth_h * (k1 + 2.0 * k2 + 2.0 * k3 + k4);\n');
fprintf(fid, 'end\n');
fprintf(fid, 'x_next = xk;\n');
fprintf(fid, 'end\n');
end

function write_disc_step_jac_wrapper(file_path, n_sub, Fx_safe_lim, params_ver)
fid = fopen(file_path, 'w');
assert(fid > 0, 'generate_nmpc_dynamics:OpenFailed', 'Cannot open %s', file_path);
c = onCleanup(@() fclose(fid));

fprintf(fid, 'function [x_next, Ad, Bd] = nmpc_disc_step_jac(x, u, Ts, R_star)\n');
fprintf(fid, '%%NMPC_DISC_STEP_JAC Pure-numeric %d-substep variational RK4 step & exact Jacobians.\n', n_sub);
fprintf(fid, '%% Auto-generated by controllers/generate_nmpc_dynamics.m (vehicle_params v%s).\n', params_ver);
fprintf(fid, '%% Propagates exact analytical sensitivities (Ad = df_disc/dx, Bd = df_disc/du)\n');
fprintf(fid, '%% through every RK4 stage using symbolic-generated nmpc_ct_dyn_jac_gen.m.\n');
fprintf(fid, 'if nargin < 3 || isempty(Ts), Ts = 0.02; end\n');
fprintf(fid, 'if nargin < 4 || isempty(R_star), R_star = 25.0; end\n\n');
fprintf(fid, 'u_safe = u;\n');
fprintf(fid, 'Fx_lim = %.15g;\n', Fx_safe_lim);
fprintf(fid, 'if u_safe(2) > Fx_lim\n');
fprintf(fid, '    u_safe(2) = Fx_lim;\n');
fprintf(fid, 'elseif u_safe(2) < -Fx_lim\n');
fprintf(fid, '    u_safe(2) = -Fx_lim;\n');
fprintf(fid, 'end\n\n');
fprintf(fid, 'h = Ts / %d.0;\n', n_sub);
fprintf(fid, 'half_h = 0.5 * h;\n');
fprintf(fid, 'sixth_h = h / 6.0;\n');
fprintf(fid, 'I5 = eye(5);\n\n');
fprintf(fid, 'xk = x;\n');
fprintf(fid, 'Ad = I5;\n');
fprintf(fid, 'Bd = zeros(5, 2);\n\n');
fprintf(fid, 'for s = 1:%d\n', n_sub);
fprintf(fid, '    [k1, f1x, f1u] = nmpc_ct_dyn_jac_gen(xk, u_safe, R_star);\n');
fprintf(fid, '    A1 = f1x;\n');
fprintf(fid, '    B1 = f1u;\n\n');
fprintf(fid, '    [k2, f2x, f2u] = nmpc_ct_dyn_jac_gen(xk + half_h * k1, u_safe, R_star);\n');
fprintf(fid, '    A2 = f2x * (I5 + half_h * A1);\n');
fprintf(fid, '    B2 = f2x * (half_h * B1) + f2u;\n\n');
fprintf(fid, '    [k3, f3x, f3u] = nmpc_ct_dyn_jac_gen(xk + half_h * k2, u_safe, R_star);\n');
fprintf(fid, '    A3 = f3x * (I5 + half_h * A2);\n');
fprintf(fid, '    B3 = f3x * (half_h * B2) + f3u;\n\n');
fprintf(fid, '    [k4, f4x, f4u] = nmpc_ct_dyn_jac_gen(xk + h * k3, u_safe, R_star);\n');
fprintf(fid, '    A4 = f4x * (I5 + h * A3);\n');
fprintf(fid, '    B4 = f4x * (h * B3) + f4u;\n\n');
fprintf(fid, '    xk = xk + sixth_h * (k1 + 2.0 * k2 + 2.0 * k3 + k4);\n');
fprintf(fid, '    As = I5 + sixth_h * (A1 + 2.0 * A2 + 2.0 * A3 + A4);\n');
fprintf(fid, '    Bs = sixth_h * (B1 + 2.0 * B2 + 2.0 * B3 + B4);\n\n');
fprintf(fid, '    Bd = As * Bd + Bs;\n');
fprintf(fid, '    Ad = As * Ad;\n');
fprintf(fid, 'end\n');
fprintf(fid, 'x_next = xk;\n');
fprintf(fid, 'end\n');
end

function val = get_opt(opts, field, default_val)
if isfield(opts, field) && ~isempty(opts.(field))
    val = opts.(field);
else
    val = default_val;
end
end
