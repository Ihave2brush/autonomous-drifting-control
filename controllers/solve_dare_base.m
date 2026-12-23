function [K, P, info] = solve_dare_base(A, B, Q, R, opts)
%SOLVE_DARE_BASE Solve Discrete-time Algebraic Riccati Equation (DARE)
%   P = A'*P*A - A'*P*B*(R + B'*P*B)^-1*B'*P*A + Q
%   K = (R + B'*P*B)^-1 * B'*P*A
%
%   [K, P, info] = solve_dare_base(A, B, Q, R, opts)
%
% Solver backends (opts.solver_backend):
%   - 'base_matlab' (default): Structure-Preserving Doubling Algorithm (SDA)
%     with symmetric polishing steps. Pure Base MATLAB (NO Control System Toolbox).
%   - 'mathworks_toolbox': Reserved interface calling dlqr(A, B, Q, R) when
%     Control System Toolbox is installed; throws 'drift:ToolboxUnavailable'
%     otherwise (for future DOC-03 Sec. 4.7 validation).
%
% Options:
%   opts.solver_backend  - 'base_matlab' (default) | 'mathworks_toolbox'
%   opts.tol             - Relative convergence tolerance (default: 1e-14)
%   opts.max_iter        - Max SDA iterations (default: 60)

if nargin < 5 || isempty(opts)
    opts = struct();
end

backend  = lower(char(get_opt(opts, 'solver_backend', 'base_matlab')));
tol      = get_opt(opts, 'tol', 1e-14);
max_iter = get_opt(opts, 'max_iter', 60);

n = size(A, 1);
m = size(B, 2);
assert(size(A, 2) == n, 'solve_dare_base:DimA', 'A must be square.');
assert(size(B, 1) == n, 'solve_dare_base:DimB', 'B row count must match A.');
assert(isequal(size(Q), [n, n]), 'solve_dare_base:DimQ', 'Q must match A.');
assert(isequal(size(R), [m, m]), 'solve_dare_base:DimR', 'R must be m-by-m.');

Q = 0.5 * (Q + Q.');
R = 0.5 * (R + R.');

if strcmp(backend, 'mathworks_toolbox')
    if exist('dlqr', 'file') ~= 2
        error('drift:ToolboxUnavailable', ...
            ['solver_backend ''mathworks_toolbox'' requires Control System Toolbox (dlqr), ', ...
             'which is not installed in this MATLAB environment. Use ''base_matlab''.']);
    end
    [K, P, cl_eigs] = dlqr(A, B, Q, R);
    P = 0.5 * (P + P.');
    res_mat = P - (A.' * P * A - A.' * P * B * K + Q);
    info = struct( ...
        'solver_backend', 'mathworks_toolbox', ...
        'iterations', NaN, ...
        'riccati_residual_abs', norm(res_mat, inf), ...
        'riccati_residual_rel', norm(res_mat, inf) / max(1.0, norm(P, inf)), ...
        'closed_loop_eigs', cl_eigs, ...
        'max_abs_cl_eig', max(abs(cl_eigs)), ...
        'converged', true);
    return
elseif ~strcmp(backend, 'base_matlab')
    error('solve_dare_base:UnknownBackend', ...
        'Unknown solver_backend "%s". Expected ''base_matlab'' or ''mathworks_toolbox''.', backend);
end

% Check R is strictly positive definite
[~, p_chol] = chol(R);
assert(p_chol == 0, 'solve_dare_base:RNotPD', 'R must be symmetric positive definite.');

% Structure-Preserving Doubling Algorithm (SDA)
% Converges quadratically: iteration k corresponds to horizon 2^k.
Ak = A;
Gk = B * (R \ B.');
Gk = 0.5 * (Gk + Gk.');
Hk = Q;
In = eye(n);

converged = false;
iter = 0;
for iter = 1:max_iter
    W = In + Gk * Hk;
    V_A = W \ Ak;
    V_G = W \ Gk;

    A_next = Ak * V_A;
    G_next = Gk + Ak * V_G * Ak.';
    H_next = Hk + Ak.' * Hk * V_A;

    G_next = 0.5 * (G_next + G_next.');
    H_next = 0.5 * (H_next + H_next.');

    rel_change = norm(H_next - Hk, 'fro') / max(1.0, norm(H_next, 'fro'));
    Ak = A_next;
    Gk = G_next;
    Hk = H_next;

    if rel_change < tol && norm(Ak, 'fro') < 1e-10
        converged = true;
        break
    end
end

P = Hk;

% Polishing: 3 exact Riccati fixed-point iterations for full machine precision
for polish = 1:3
    S = R + B.' * P * B;
    S = 0.5 * (S + S.');
    K = S \ (B.' * P * A);
    P_new = Q + A.' * P * A - A.' * P * B * K;
    P = 0.5 * (P_new + P_new.');
end

S = R + B.' * P * B;
S = 0.5 * (S + S.');
K = S \ (B.' * P * A);

res_mat = P - (A.' * P * A - A.' * P * B * K + Q);
res_abs = norm(res_mat, inf);
res_rel = res_abs / max(1.0, norm(P, inf));
cl_eigs = eig(A - B * K);
max_cl  = max(abs(cl_eigs));

if res_rel < 1e-11 && max_cl < 1.0
    converged = true;
end

info = struct();
info.solver_backend = 'base_matlab';
info.algorithm = 'SDA_plus_Riccati_polish';
info.iterations = iter;
info.riccati_residual_abs = res_abs;
info.riccati_residual_rel = res_rel;
info.closed_loop_eigs = cl_eigs;
info.max_abs_cl_eig = max_cl;
info.converged = converged;
end

function val = get_opt(opts, field, default_val)
if isfield(opts, field) && ~isempty(opts.(field))
    val = opts.(field);
else
    val = default_val;
end
end
