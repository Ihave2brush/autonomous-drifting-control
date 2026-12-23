function [ctrl_fn, ctrl_state0, cfg] = rl_policy_controller(policy_source, opts)
%RL_POLICY_CONTROLLER Dependency-free Base MATLAB exported PyTorch RL policy.
%
%   [ctrl_fn, ctrl_state0, cfg] = rl_policy_controller(policy_source)
%   [ctrl_fn, ctrl_state0, cfg] = rl_policy_controller(policy_source, opts)
%
% Executes an exported 2-hidden-layer tanh MLP policy using ONLY Base MATLAB
% matrix multiplication + tanh (ZERO Deep Learning / RL Toolbox dependency).
%
% Conforms strictly to the unified closed-loop controller signature:
%   [u_cmd, ctrl_state, info] = ctrl_fn(x5, u_prev, t, ctrl_state)
% where:
%   x5     = [vx; vy; r; e_r; e_chi]            (5x1 double, SI)
%   u_prev = [delta_applied_prev; Fx_r_prev]    (2x1 double, SI)
%   t      = current simulation time [s]
%   info   = struct('status', 0, 'iterations', 1, ...
%                   'solver_backend', 'pytorch_exported', ...
%                   'fallback_used', false)
%
% Inputs:
%   policy_source - Path to exported .mat or .json policy file, OR ablation tag
%                   ('RL-Base', 'RL-DR', 'RL-DR-Hist') resolved under
%                   results/exp07_rl/policies/<tag>_policy.mat.
%   opts          - Optional struct (reserved for future overrides).
%
% Outputs:
%   ctrl_fn     - Standard controller handle @(x5, u_prev, t, ctrl_state)
%   ctrl_state0 - Initial controller state struct (uninitialized ring buffer)
%   cfg         - Loaded numeric policy weights, normalization constants, & metadata

if nargin < 2 || isempty(opts)
    opts = struct();
end

root = fileparts(fileparts(mfilename('fullpath')));
policy_path = resolve_policy_path(policy_source, root);
cfg = load_policy_file(policy_path);

% Optional zero-shot equilibrium reference override (e.g. Exp 8 R=20/30 m)
% Policy network weights remain 100% frozen from R*=25 m training.
if isfield(opts, 'override_eq') && ~isempty(opts.override_eq)
    eq_ov = opts.override_eq;
    cfg.x5_star = double(eq_ov.x5_star(:));
    cfg.u_star  = double(eq_ov.u_star(:));
    cfg.beta_star = double(eq_ov.beta_rad);
    cfg.V_star    = double(eq_ov.V_m_s);
end

% Initial state: empty history buffer so step 1 fills all K_hist slots with o_0
ctrl_state0 = struct( ...
    'initialized', false, ...
    'obs_buf', zeros(cfg.obs_dim, 1));

% Pre-extract hot-path constants into closure for minimum per-step latency (< 0.05 ms)
W1 = cfg.W1; b1 = cfg.b1;
W2 = cfg.W2; b2 = cfg.b2;
W3 = cfg.W3; b3 = cfg.b3;
K_hist = cfg.K_hist;
frame_dim = cfg.frame_dim;
obs_dim = cfg.obs_dim;

vx_star    = cfg.x5_star(1);
vy_star    = cfg.x5_star(2);
r_star     = cfg.x5_star(3);
beta_star  = cfg.beta_star;
V_star     = cfg.V_star;
delta_star = cfg.u_star(1);
Fx_star    = cfg.u_star(2);

inv_s1 = 1.0 / cfg.obs_scale(1);
inv_s2 = 1.0 / cfg.obs_scale(2);
inv_s3 = 1.0 / cfg.obs_scale(3);
inv_s4 = 1.0 / cfg.obs_scale(4);
inv_s5 = 1.0 / cfg.obs_scale(5);
inv_s6 = 1.0 / cfg.obs_scale(6);
inv_s7 = 1.0 / cfg.obs_scale(7);
inv_s8 = 1.0 / cfg.obs_scale(8);
inv_s9 = 1.0 / cfg.obs_scale(9);

act_scale_d = cfg.action_scale(1);
act_scale_f = cfg.action_scale(2);
d_min = cfg.u_min(1); d_max = cfg.u_max(1);
f_min = cfg.u_min(2); f_max = cfg.u_max(2);

ctrl_fn = @step_policy;

    function [u_cmd, ctrl_state, info] = step_policy(x5, u_prev, ~, ctrl_state)
        % 1) Build exact 9D rotation-invariant normalized frame o_t
        vx = x5(1);
        vy = x5(2);
        r  = x5(3);
        e_r = x5(4);
        e_chi = atan2(sin(x5(5)), cos(x5(5)));
        beta = atan2(vy, vx);
        db = beta - beta_star;
        e_beta = atan2(sin(db), cos(db));
        V = hypot(vx, vy);

        o_t = [ ...
            (vx - vx_star) * inv_s1; ...
            (vy - vy_star) * inv_s2; ...
            (r  - r_star)  * inv_s3; ...
            e_r            * inv_s4; ...
            e_chi          * inv_s5; ...
            e_beta         * inv_s6; ...
            (V  - V_star)  * inv_s7; ...
            (u_prev(1) - delta_star) * inv_s8; ...
            (u_prev(2) - Fx_star)    * inv_s9];

        % 2) History ring buffer (at t=0 initialize all K_hist slots to o_0)
        if K_hist == 1
            obs = o_t;
            ctrl_state.initialized = true;
            ctrl_state.obs_buf = o_t;
        else
            if ~isstruct(ctrl_state) || ~isfield(ctrl_state, 'initialized') || ~ctrl_state.initialized
                obs = repmat(o_t, K_hist, 1);
                ctrl_state = struct('initialized', true, 'obs_buf', obs);
            else
                obs = [o_t; ctrl_state.obs_buf(1:(obs_dim - frame_dim))];
                ctrl_state.obs_buf = obs;
            end
        end

        % 3) Pure Base-MATLAB 2-hidden-layer tanh MLP forward pass
        h1 = tanh(W1 * obs + b1);
        h2 = tanh(W2 * h1  + b2);
        a  = tanh(W3 * h2  + b3);

        % 4) Bounded smooth incremental action mapping
        d_cmd = u_prev(1) + a(1) * act_scale_d;
        if d_cmd < d_min
            d_cmd = d_min;
        elseif d_cmd > d_max
            d_cmd = d_max;
        end

        f_cmd = u_prev(2) + a(2) * act_scale_f;
        if f_cmd < f_min
            f_cmd = f_min;
        elseif f_cmd > f_max
            f_cmd = f_max;
        end

        u_cmd = [d_cmd; f_cmd];

        info = struct( ...
            'status', 0, ...
            'iterations', 1, ...
            'solver_backend', 'pytorch_exported', ...
            'fallback_used', false);
    end
end

% =========================================================================
% Local Helpers
% =========================================================================
function policy_path = resolve_policy_path(policy_source, root)
p_str = char(policy_source);
if exist(p_str, 'file') == 2
    policy_path = p_str;
    return;
end
cand_json = fullfile(root, 'results', 'exp07_rl', 'policies', sprintf('%s_policy.json', p_str));
if exist(cand_json, 'file') == 2
    policy_path = cand_json;
    return;
end
cand_mat = fullfile(root, 'results', 'exp07_rl', 'policies', sprintf('%s_policy.mat', p_str));
if exist(cand_mat, 'file') == 2
    policy_path = cand_mat;
    return;
end
error('rl_policy_controller:PolicyNotFound', ...
    'Exported RL policy file not found: %s', p_str);
end

function cfg = load_policy_file(policy_path)
[~, ~, ext] = fileparts(policy_path);
if strcmpi(ext, '.mat')
    raw = load(policy_path);
    cfg = struct();
    cfg.policy_path = policy_path;
    cfg.ablation_tag = char(raw.ablation_tag);
    cfg.solver_backend = 'pytorch_exported';
    cfg.activation = char(raw.activation);
    cfg.K_hist = round(double(raw.K_hist));
    cfg.frame_dim = round(double(raw.frame_dim));
    cfg.obs_dim = round(double(raw.obs_dim));
    cfg.hidden_size = round(double(raw.hidden_size));
    cfg.Ts_ctrl = double(raw.Ts_ctrl);
    cfg.x5_star = double(raw.x5_star(:));
    cfg.u_star = double(raw.u_star(:));
    cfg.beta_star = double(raw.beta_star);
    cfg.V_star = double(raw.V_star);
    cfg.R_star = double(raw.R_star);
    cfg.obs_scale = double(raw.obs_scale(:));
    cfg.action_scale = double(raw.action_scale(:));
    cfg.u_min = double(raw.u_min(:));
    cfg.u_max = double(raw.u_max(:));
    cfg.W1 = double(raw.W1);
    cfg.b1 = double(raw.b1(:));
    cfg.W2 = double(raw.W2);
    cfg.b2 = double(raw.b2(:));
    cfg.W3 = double(raw.W3);
    cfg.b3 = double(raw.b3(:));
    cfg.training_cost = struct( ...
        'applicable', true, ...
        'num_envs', double(raw.num_envs), ...
        'total_env_steps', double(raw.total_env_steps), ...
        'wall_time_s', double(raw.wall_time_s), ...
        'gpu_device', char(raw.gpu_device), ...
        'num_seeds', double(raw.num_seeds), ...
        'ablation_tag', char(raw.ablation_tag));
    cfg.seed = double(raw.seed);
elseif strcmpi(ext, '.json')
    raw = jsondecode(fileread(policy_path));
    cfg = struct();
    cfg.policy_path = policy_path;
    cfg.ablation_tag = char(raw.ablation_tag);
    cfg.solver_backend = 'pytorch_exported';
    cfg.activation = char(raw.activation);
    cfg.K_hist = round(double(raw.K_hist));
    cfg.frame_dim = round(double(raw.frame_dim));
    cfg.obs_dim = round(double(raw.obs_dim));
    cfg.hidden_size = round(double(raw.hidden_size));
    cfg.Ts_ctrl = double(raw.Ts_ctrl);
    cfg.x5_star = double(raw.x5_star(:));
    cfg.u_star = double(raw.u_star(:));
    cfg.beta_star = double(raw.beta_star);
    cfg.V_star = double(raw.V_star);
    cfg.R_star = double(raw.R_star);
    cfg.obs_scale = double(raw.obs_scale(:));
    cfg.action_scale = double(raw.action_scale(:));
    cfg.u_min = double(raw.u_min(:));
    cfg.u_max = double(raw.u_max(:));
    cfg.W1 = double(raw.weights.W1);
    cfg.b1 = double(raw.weights.b1(:));
    cfg.W2 = double(raw.weights.W2);
    cfg.b2 = double(raw.weights.b2(:));
    cfg.W3 = double(raw.weights.W3);
    cfg.b3 = double(raw.weights.b3(:));
    tm = raw.training_metadata;
    % Published policies omit training telemetry. Keep missing costs distinct from zero.
    if ~isfield(tm, 'wall_time_s')
        tm.num_envs = NaN;
        tm.total_env_steps = NaN;
        tm.wall_time_s = NaN;
        tm.gpu_device = '';
    end
    cfg.training_cost = struct( ...
        'applicable', true, ...
        'num_envs', double(tm.num_envs), ...
        'total_env_steps', double(tm.total_env_steps), ...
        'wall_time_s', double(tm.wall_time_s), ...
        'gpu_device', char(tm.gpu_device), ...
        'num_seeds', double(tm.num_seeds), ...
        'ablation_tag', char(raw.ablation_tag));
    cfg.seed = double(tm.seed);
else
    error('rl_policy_controller:UnsupportedFormat', ...
        'Unsupported policy file extension "%s" (expected .mat or .json).', ext);
end
end
