function [ctrl_fn, ctrl_state, cfg] = lqr_controller(mode, opts)
%LQR_CONTROLLER Build Wave 2 harness-compatible LQR-3D or LQR-5D drift controller.
%
%   [ctrl_fn, ctrl_state, cfg] = lqr_controller(mode, opts)
%
% Modes:
%   - '3d': Pure attitude/speed stabilization on [vx; vy; r] - x3*
%           (deliberately ignores e_r, e_chi to demonstrate circle-center drift).
%   - '5d': Full rotation-invariant polar stabilization on [vx; vy; r; e_r; e_chi] - x5*
%           (stabilizes drift attitude AND corrects circular radius deviation).
%
% Options (all optional):
%   opts.solver_backend  - 'base_matlab' (default) | 'mathworks_toolbox'
%   opts.eq_spec_path    - Path to config/equilibrium_spec.json
%   opts.weights_path    - Path to config/tier1_weights.json
%   opts.Q               - Optional custom Q matrix override (3x3 or 5x5)
%   opts.R               - Optional custom R matrix override (2x2)
%   opts.branch          - Equilibrium branch ('drift', default, or 'normal')
%   opts.eq_override     - Optional custom equilibrium struct (e.g., R=20 or R=30)
%
% Returned controller handle signature (Wave 2 eval/run_closed_loop_sim.m):
%   [u_cmd, ctrl_state, info] = ctrl_fn(x5, u_prev, t, ctrl_state)
% Note: Actuator rate & amplitude limits are enforced externally by the
% shared plant/harness (models/apply_actuator_limits.m), never silently hidden.

if nargin < 1 || isempty(mode)
    mode = '5d';
end
if nargin < 2 || isempty(opts)
    opts = struct();
end

mode = lower(char(mode));
assert(strcmp(mode, '3d') || strcmp(mode, '5d'), ...
    'lqr_controller:InvalidMode', 'mode must be ''3d'' or ''5d''.');

root = fileparts(fileparts(mfilename('fullpath')));
eq_path = char(get_opt(opts, 'eq_spec_path', fullfile(root, 'config', 'equilibrium_spec.json')));
w_path  = char(get_opt(opts, 'weights_path', fullfile(root, 'config', 'tier1_weights.json')));
backend = lower(char(get_opt(opts, 'solver_backend', 'base_matlab')));
branch  = lower(char(get_opt(opts, 'branch', 'drift')));

if isfield(opts, 'eq_override') && ~isempty(opts.eq_override)
    eq = opts.eq_override;
else
    assert(exist(eq_path, 'file') == 2, 'lqr_controller:MissingEqSpec', ...
        'Equilibrium spec not found: %s', eq_path);
    sp = jsondecode(fileread(eq_path));
    eq = sp.nominal.(branch);
end

x5_star = double(eq.x5_star(:));
x3_star = double(eq.x3_star(:));
u_star  = double(eq.u_star(:));
Ad3 = double(eq.Ad3);
Bd3 = double(eq.Bd3);
Ad5 = double(eq.Ad5);
Bd5 = double(eq.Bd5);

% Load Q and R (from override or frozen config/tier1_weights.json)
has_Q_override = isfield(opts, 'Q') && ~isempty(opts.Q);
has_R_override = isfield(opts, 'R') && ~isempty(opts.R);
if ~has_Q_override || ~has_R_override
    assert(exist(w_path, 'file') == 2, 'lqr_controller:MissingWeights', ...
        'Shared weights file not found: %s (supply opts.Q and opts.R for tuning).', w_path);
    w = jsondecode(fileread(w_path));
end

if has_Q_override
    Q = double(opts.Q);
else
    if strcmp(mode, '3d')
        Q = double(w.Q_3);
    else
        Q = double(w.Q_5);
    end
end

if has_R_override
    R = double(opts.R);
else
    R = double(w.R);
end

dare_opts = struct('solver_backend', backend);
if strcmp(mode, '3d')
    [K, P, dare_info] = solve_dare_base(Ad3, Bd3, Q, R, dare_opts);
    K_full = [K, zeros(2, 2)]; % zero feedback on [e_r; e_chi]
    ctrl_id = 'LQR-3D';
else
    [K, P, dare_info] = solve_dare_base(Ad5, Bd5, Q, R, dare_opts);
    K_full = K;
    ctrl_id = 'LQR-5D';
end

assert(dare_info.converged && dare_info.max_abs_cl_eig < 1.0, ...
    'lqr_controller:UnstableLQR', ...
    'DARE failed to stabilize %s system (max |eig| = %.6f).', ctrl_id, dare_info.max_abs_cl_eig);

cfg = struct();
cfg.controller_id = ctrl_id;
cfg.mode = mode;
cfg.solver_backend = backend;
cfg.x3_star = x3_star;
cfg.x5_star = x5_star;
cfg.u_star  = u_star;
cfg.Q = Q;
cfg.R = R;
cfg.K = K;
cfg.K_full = K_full;
cfg.P = P;
cfg.dare_info = dare_info;

ctrl_state = struct( ...
    'step_count', 0, ...
    'controller_id', ctrl_id, ...
    'mode', mode, ...
    'solver_backend', backend);

% Pre-bind constants for ultra-fast, zero-overhead 50 Hz step evaluation
info_template = struct( ...
    'status', 0, ...
    'iterations', 1, ...
    'solver_backend', backend, ...
    'fallback_used', false);

ctrl_fn = @(x5, u_prev, t, st) lqr_step(x5, st, x5_star, u_star, K_full, info_template);
end

function [u_cmd, st, info] = lqr_step(x5, st, x5_star, u_star, K_full, info_template)
dx = x5(:) - x5_star;
% Wrap angular error e_chi to (-pi, pi] for numerical hygiene
dx(5) = atan2(sin(dx(5)), cos(dx(5)));
u_cmd = u_star - K_full * dx;
st.step_count = st.step_count + 1;
info = info_template;
end

function val = get_opt(opts, field, default_val)
if isfield(opts, field) && ~isempty(opts.(field))
    val = opts.(field);
else
    val = default_val;
end
end
