function lin = linearize_vehicle(x_eq, u_eq, R_star, params, opts)
%LINEARIZE_VEHICLE Exact Symbolic 3D & 5D linearization, ZOH discretization,
% finite-difference cross-check, eigenvalues, and controllability analysis.
%
%   lin = linearize_vehicle(x_eq, u_eq, R_star, params, opts)
%
% Uses Symbolic Math Toolbox to derive 100% exact continuous-time Jacobians
% (A3, B3) for x3 = [vx; vy; r] and (A5, B5) for x5 = [vx; vy; r; e_r; e_chi]
% with control u = [delta; Fx_r], then discretizes both at Ts (default 0.02 s)
% via exact Base MATLAB block matrix exponential expm (NO Control System Toolbox!).
%
% Inputs:
%   x_eq    - 3x1 [vx; vy; r] or 5x1 [vx; vy; r; e_r; e_chi] operating state
%   u_eq    - 2x1 [delta_rad; Fx_r_N] operating input
%   R_star  - Target circular path radius [m] (> 0)
%   params  - Struct from load_vehicle_params()
%   opts    - Optional struct:
%               .mu_scale (default 1.0)
%               .Ts       (default 0.02 s)
%               .fd_steps (default [1e-6, 1e-7])
%               .check_fd (default true)

if nargin < 5 || isempty(opts)
    opts = struct();
end

mu_scale = get_opt(opts, 'mu_scale', 1.0);
Ts       = get_opt(opts, 'Ts', 0.02);
fd_steps = get_opt(opts, 'fd_steps', [1e-6, 1e-7]);
check_fd = get_opt(opts, 'check_fd', true);

x_eq = x_eq(:);
u_eq = u_eq(:);
if numel(x_eq) == 3
    x5 = [x_eq; 0.0; 0.0];
elseif numel(x_eq) == 5
    x5 = x_eq;
else
    error('linearize_vehicle:InvalidStateDim', 'x_eq must have length 3 or 5.');
end
assert(numel(u_eq) == 2, 'linearize_vehicle:InvalidInputDim', 'u_eq must have length 2.');
assert(R_star > 0 && isfinite(R_star), 'linearize_vehicle:InvalidR', 'R_star must be > 0.');
assert(x5(1) > 0.1, 'linearize_vehicle:InvalidVx', 'vx must be positive for forward linearization.');

q_r = mu_scale * params.rear.mu_nom * params.Fz_r;
eps_F = params.epsilon_F_ratio * q_r;
Fx_r_cmd = u_eq(2);

% Identify active smooth branch of rear friction circle
in_friction_interior = (Fx_r_cmd >= 0.0) && (Fx_r_cmd^2 < (q_r^2 - eps_F^2));

% Evaluate compiled Symbolic Math Toolbox exact analytical Jacobians
sym_funcs = get_symbolic_lin_functions();
pvec = [R_star, mu_scale, params.m, params.Iz, params.lf, params.lr, ...
        params.Fz_f, params.Fz_r, params.epsilon_F_ratio, ...
        params.front.B, params.front.C, params.front.E, params.front.mu_nom, ...
        params.rear.B,  params.rear.C,  params.rear.E,  params.rear.mu_nom];

if in_friction_interior
    A5 = sym_funcs.A5_int(x5, u_eq, pvec);
    B5 = sym_funcs.B5_int(x5, u_eq, pvec);
else
    A5 = sym_funcs.A5_floor(x5, u_eq, pvec);
    B5 = sym_funcs.B5_floor(x5, u_eq, pvec);
end

A3 = A5(1:3, 1:3);
B3 = B5(1:3, :);

% Exact ZOH discretization via Van Loan block matrix exponential (Base MATLAB)
M3 = expm([A3, B3; zeros(2, 5)] * Ts);
Ad3 = M3(1:3, 1:3);
Bd3 = M3(1:3, 4:5);

M5 = expm([A5, B5; zeros(2, 7)] * Ts);
Ad5 = M5(1:5, 1:5);
Bd5 = M5(1:5, 6:7);

% Eigenvalues and stability diagnostics
eig_A3  = eig(A3);
eig_Ad3 = eig(Ad3);
eig_A5  = eig(A5);
eig_Ad5 = eig(Ad5);

% Controllability (manual Base MATLAB [B, A*B, ..., A^(n-1)*B])
% Compute both raw SI and physically scaled (u_tilde = [delta/delta_max; Fx_r/Fx_max])
u_scale = diag([params.delta_max, params.Fx_r_max_nominal]);

ctrb_3d_cont = analyze_ctrb(A3, B3, u_scale);
ctrb_5d_cont = analyze_ctrb(A5, B5, u_scale);
ctrb_3d_disc = analyze_ctrb(Ad3, Bd3, u_scale);
ctrb_5d_disc = analyze_ctrb(Ad5, Bd5, u_scale);

% Multi-step central finite-difference verification directly against S2 Plant
fd_check = struct();
if check_fd
    n_h = numel(fd_steps);
    fd_check.h_values = fd_steps(:).';
    fd_check.max_diff_A3 = zeros(1, n_h);
    fd_check.max_diff_B3 = zeros(1, n_h);
    fd_check.max_diff_A5 = zeros(1, n_h);
    fd_check.max_diff_B5 = zeros(1, n_h);
    for k = 1:n_h
        h = fd_steps(k);
        [A5_fd, B5_fd] = numeric_fd_jacobian(x5, u_eq, R_star, params, mu_scale, h);
        fd_check.max_diff_A3(k) = max(abs(A3 - A5_fd(1:3, 1:3)), [], 'all');
        fd_check.max_diff_B3(k) = max(abs(B3 - B5_fd(1:3, :)), [], 'all');
        fd_check.max_diff_A5(k) = max(abs(A5 - A5_fd), [], 'all');
        fd_check.max_diff_B5(k) = max(abs(B5 - B5_fd), [], 'all');
    end
    fd_check.max_diff_overall = max([fd_check.max_diff_A5, fd_check.max_diff_B5]);
end

lin = struct();
lin.x3_eq = x5(1:3);
lin.x5_eq = x5;
lin.u_eq = u_eq;
lin.R_star = R_star;
lin.mu_scale = mu_scale;
lin.Ts = Ts;
lin.in_friction_interior = in_friction_interior;
lin.A3 = A3;
lin.B3 = B3;
lin.Ad3 = Ad3;
lin.Bd3 = Bd3;
lin.A5 = A5;
lin.B5 = B5;
lin.Ad5 = Ad5;
lin.Bd5 = Bd5;
lin.eig_A3 = eig_A3;
lin.eig_Ad3 = eig_Ad3;
lin.eig_A5 = eig_A5;
lin.eig_Ad5 = eig_Ad5;
lin.max_real_eig_A3 = max(real(eig_A3));
lin.max_abs_eig_Ad3 = max(abs(eig_Ad3));
lin.max_real_eig_A5 = max(real(eig_A5));
lin.max_abs_eig_Ad5 = max(abs(eig_Ad5));
lin.is_unstable_3d = any(real(eig_A3) > 1e-9);
lin.is_unstable_5d = any(real(eig_A5) > 1e-9);
lin.ctrb_3d_cont = ctrb_3d_cont;
lin.ctrb_5d_cont = ctrb_5d_cont;
lin.ctrb_3d_disc = ctrb_3d_disc;
lin.ctrb_5d_disc = ctrb_5d_disc;
lin.fd_check = fd_check;
end

% =========================================================================
% Compiled Symbolic Math Toolbox exact 5D Jacobians (cached once)
% =========================================================================
function funcs = get_symbolic_lin_functions()
persistent cached_lin
if ~isempty(cached_lin)
    funcs = cached_lin;
    return
end

vx_s    = sym('vx_s',    'real');
vy_s    = sym('vy_s',    'real');
r_s     = sym('r_s',     'real');
er_s    = sym('er_s',    'real');
echi_s  = sym('echi_s',  'real');
delta_s = sym('delta_s', 'real');
Fxr_s   = sym('Fxr_s',   'real');

R_star_s    = sym('R_star_s',    'real');
mu_scale_s  = sym('mu_scale_s',  'real');
m_s         = sym('m_s',         'real');
Iz_s        = sym('Iz_s',        'real');
lf_s        = sym('lf_s',        'real');
lr_s        = sym('lr_s',        'real');
Fz_f_s      = sym('Fz_f_s',      'real');
Fz_r_s      = sym('Fz_r_s',      'real');
eps_ratio_s = sym('eps_ratio_s', 'real');
Bf_s        = sym('Bf_s',        'real');
Cf_s        = sym('Cf_s',        'real');
Ef_s        = sym('Ef_s',        'real');
mu_nf_s     = sym('mu_nf_s',     'real');
Br_s        = sym('Br_s',        'real');
Cr_s        = sym('Cr_s',        'real');
Er_s        = sym('Er_s',        'real');
mu_nr_s     = sym('mu_nr_s',     'real');

x5_sym = [vx_s; vy_s; r_s; er_s; echi_s];
u_sym  = [delta_s; Fxr_s];
p_sym  = [R_star_s, mu_scale_s, m_s, Iz_s, lf_s, lr_s, Fz_f_s, Fz_r_s, eps_ratio_s, ...
          Bf_s, Cf_s, Ef_s, mu_nf_s, Br_s, Cr_s, Er_s, mu_nr_s];

cd = cos(delta_s);
sd = sin(delta_s);
vxf_t =  vx_s * cd + (vy_s + lf_s * r_s) * sd;
vyf_t = -vx_s * sd + (vy_s + lf_s * r_s) * cd;

alpha_f = -atan(vyf_t / vxf_t);
alpha_r = -atan((vy_s - lr_s * r_s) / vx_s);

Df = mu_scale_s * mu_nf_s * Fz_f_s;
qr = mu_scale_s * mu_nr_s * Fz_r_s;

zf = Bf_s * alpha_f;
Fy_f = Df * sin(Cf_s * atan(zf - Ef_s * (zf - atan(zf))));
zr = Br_s * alpha_r;
sr = sin(Cr_s * atan(zr - Er_s * (zr - atan(zr))));

Fx_f_body = -Fy_f * sd;
Fy_f_body =  Fy_f * cd;

% Branch 1: Smooth friction-circle interior (Fy_r_cap = sqrt(qr^2 - Fxr^2))
Fy_r_int = sqrt(qr^2 - Fxr_s^2) * sr;
dx5_int = build_5d_rhs(vx_s, vy_s, r_s, er_s, echi_s, Fx_f_body, Fy_f_body, Fxr_s, Fy_r_int, m_s, Iz_s, lf_s, lr_s, R_star_s);
A5_int_sym = jacobian(dx5_int, x5_sym);
B5_int_sym = jacobian(dx5_int, u_sym);

% Branch 2: Smooth friction-circle floor (Fy_r_cap = eps_ratio * qr, Fxr_eff = qr)
Fy_r_flr = (eps_ratio_s * qr) * sr;
dx5_flr = build_5d_rhs(vx_s, vy_s, r_s, er_s, echi_s, Fx_f_body, Fy_f_body, qr, Fy_r_flr, m_s, Iz_s, lf_s, lr_s, R_star_s);
A5_flr_sym = jacobian(dx5_flr, x5_sym);
B5_flr_sym = jacobian(dx5_flr, u_sym);

cached_lin = struct();
cached_lin.A5_int   = matlabFunction(A5_int_sym, 'Vars', {x5_sym, u_sym, p_sym});
cached_lin.B5_int   = matlabFunction(B5_int_sym, 'Vars', {x5_sym, u_sym, p_sym});
cached_lin.A5_floor = matlabFunction(A5_flr_sym, 'Vars', {x5_sym, u_sym, p_sym});
cached_lin.B5_floor = matlabFunction(B5_flr_sym, 'Vars', {x5_sym, u_sym, p_sym});
funcs = cached_lin;
end

function dx5 = build_5d_rhs(vx, vy, r, er, echi, Fx_f_body, Fy_f_body, Fx_r_eff, Fy_r, m, Iz, lf, lr, R_star)
dvx = (Fx_f_body + Fx_r_eff) / m + r * vy;
dvy = (Fy_f_body + Fy_r) / m - r * vx;
dr  = (lf * Fy_f_body - lr * Fy_r) / Iz;

V2 = vx^2 + vy^2;
V  = sqrt(V2);
dbeta = (vx * dvy - vy * dvx) / V2;

de_r   = -V * sin(echi);
de_chi =  r + dbeta - V * cos(echi) / (R_star + er);

dx5 = [dvx; dvy; dr; de_r; de_chi];
end

% =========================================================================
% Multi-step central finite-difference Jacobian directly on S2 Plant
% =========================================================================
function [A5_fd, B5_fd] = numeric_fd_jacobian(x5, u, R_star, params, mu_scale, h)
A5_fd = zeros(5, 5);
B5_fd = zeros(5, 2);

for j = 1:5
    xp = x5; xp(j) = xp(j) + h;
    xm = x5; xm(j) = xm(j) - h;
    A5_fd(:, j) = (eval_5d_plant(xp, u, R_star, params, mu_scale) ...
                 - eval_5d_plant(xm, u, R_star, params, mu_scale)) / (2.0 * h);
end

% Scale Fx_r finite-difference perturbation to Newton scale (~1000*h) to avoid float cancellation
hu = [h; h * 1000.0];
for j = 1:2
    up = u; up(j) = up(j) + hu(j);
    um = u; um(j) = um(j) - hu(j);
    B5_fd(:, j) = (eval_5d_plant(x5, up, R_star, params, mu_scale) ...
                 - eval_5d_plant(x5, um, R_star, params, mu_scale)) / (2.0 * hu(j));
end
end

function dx5 = eval_5d_plant(x5, u, R_star, params, mu_scale)
dx3 = vehicle_dynamics(x5(1:3), u, params, mu_scale);
derr = polar_error_kinematics(x5(4:5), x5(1:3), dx3, R_star);
dx5 = [dx3; derr];
end

% =========================================================================
% Manual Base MATLAB controllability matrix & conditioning
% =========================================================================
function info = analyze_ctrb(A, B, u_scale)
n = size(A, 1);
C_raw = build_ctrb_matrix(A, B);
sv_raw = svd(C_raw);

B_scaled = B * u_scale;
C_scaled = build_ctrb_matrix(A, B_scaled);
sv_scaled = svd(C_scaled);

info = struct();
info.n = n;
info.rank_raw = rank(C_raw);
info.rank_scaled = rank(C_scaled);
info.is_controllable = (info.rank_scaled == n);
info.singular_values_raw = sv_raw(:).';
info.cond_raw = cond(C_raw);
info.singular_values_scaled = sv_scaled(:).';
info.cond_scaled = cond(C_scaled);
end

function C = build_ctrb_matrix(A, B)
n = size(A, 1);
m = size(B, 2);
C = zeros(n, n * m);
Ak_B = B;
for k = 0:(n - 1)
    C(:, (k * m + 1):((k + 1) * m)) = Ak_B;
    Ak_B = A * Ak_B;
end
end

function val = get_opt(opts, field, default_val)
if isfield(opts, field) && ~isempty(opts.(field))
    val = opts.(field);
else
    val = default_val;
end
end
