function [ctrl_fn_w, ctrl_state_w, wcfg] = wrap_sensing_delay(ctrl_fn, ctrl_state0, opts)
%WRAP_SENSING_DELAY Add measurement noise and actuation delay around ANY controller.
%
%   [ctrl_fn_w, ctrl_state_w, wcfg] = wrap_sensing_delay(ctrl_fn, ctrl_state0, opts)
%
% Wraps a standard harness controller handle
%   [u_cmd, ctrl_state, info] = ctrl_fn(x5, u_prev, t, ctrl_state)
% so that eval/run_closed_loop_sim.m and all controllers stay UNCHANGED:
%
%   1) Measurement noise: the controller receives
%        x5_meas = x5_true + n_k,  n_k ~ N(0, diag(noise_std.^2))
%      while the plant, termination checks and evaluate_run() keep using the
%      TRUE state. Noise is pre-generated from opts.noise_seed into a table
%      indexed by the control-step counter, so (a) runs are bit-reproducible,
%      (b) the harness warm-up calls (which act on a copy of ctrl_state) do not
%      shift the sequence, and (c) every controller sees the SAME noise sequence
%      for a given seed (common random numbers -> fair comparison). The global
%      RNG state is saved and restored.
%
%   2) Actuation delay of d = opts.delay_steps control periods (d * Ts):
%      the command computed at step k is applied at step k + d. The first d
%      applied commands are opts.u_init. The harness still applies the shared
%      actuator rate/amplitude limiter to whatever is released.
%
%   3) Optional delay compensation (opts.compensate = true, d >= 1):
%      before calling the controller, the measured state is propagated d steps
%      ahead through the NOMINAL 5D model (controllers/generated/nmpc_disc_step,
%      mu_scale = 1) using the already-queued commands passed through
%      models/apply_actuator_limits.m; the controller then receives
%      (x_hat_{k+d}, u_hat_{k+d-1}).
%
% Options (all optional):
%   opts.noise_std    - 5x1 std [vx m/s; vy m/s; r rad/s; e_r m; e_chi rad] (default zeros)
%   opts.noise_seed   - integer seed for the noise table (default 0)
%   opts.delay_steps  - nonnegative integer d (default 0)
%   opts.compensate   - logical, model-based delay compensation (default false)
%   opts.u_init       - 2x1 command pre-filled into the delay queue (default [0; 0];
%                       pass the same u_init given to run_closed_loop_sim)
%   opts.Ts           - control period [s] (default 0.02)
%   opts.R_star       - target radius for the prediction model [m] (default 25.0)
%   opts.params       - struct from load_vehicle_params() (default: config/vehicle_params.json)
%   opts.max_steps    - length of the pre-generated noise table (default 4000)
%
% With noise_std = 0 and delay_steps = 0 the wrapper is an exact pass-through
% (tests/test_sensing_delay_wrapper.m checks bit-identical trajectories).
%
% Extra info fields returned to the harness (ignored by it, useful for logs):
%   info.meas_noise (5x1 noise added this step), info.delay_steps, info.compensated

if nargin < 2
    ctrl_state0 = struct();
end
if nargin < 3 || isempty(opts)
    opts = struct();
end
assert(isa(ctrl_fn, 'function_handle'), 'wrap_sensing_delay:BadHandle', ...
    'ctrl_fn must be a function handle.');

noise_std = double(get_opt(opts, 'noise_std', zeros(5, 1)));
noise_std = noise_std(:);
assert(numel(noise_std) == 5 && all(isfinite(noise_std)) && all(noise_std >= 0), ...
    'wrap_sensing_delay:BadNoise', 'noise_std must be 5 finite nonnegative values.');

d = double(get_opt(opts, 'delay_steps', 0));
assert(isscalar(d) && isfinite(d) && d >= 0 && d == round(d), ...
    'wrap_sensing_delay:BadDelay', 'delay_steps must be a nonnegative integer.');

compensate = logical(get_opt(opts, 'compensate', false));
u_init = double(get_opt(opts, 'u_init', [0; 0]));
u_init = u_init(:);
assert(numel(u_init) == 2 && all(isfinite(u_init)), 'wrap_sensing_delay:BadUinit', ...
    'u_init must be a finite 2x1 vector.');

Ts = double(get_opt(opts, 'Ts', 0.02));
R_star = double(get_opt(opts, 'R_star', 25.0));
max_steps = double(get_opt(opts, 'max_steps', 4000));
seed = double(get_opt(opts, 'noise_seed', 0));

params = get_opt(opts, 'params', []);
if compensate && d > 0
    root = fileparts(fileparts(mfilename('fullpath')));
    if isempty(params)
        params = load_vehicle_params(fullfile(root, 'config', 'vehicle_params.json'));
    end
    gen_dir = fullfile(root, 'controllers', 'generated');
    if exist(gen_dir, 'dir')
        addpath(gen_dir);
    end
    assert(exist('nmpc_disc_step', 'file') == 2, 'wrap_sensing_delay:MissingModel', ...
        'controllers/generated/nmpc_disc_step.m is required for delay compensation.');
end

% Pre-generate the noise table without disturbing the global RNG state
if any(noise_std > 0)
    rng_saved = rng;
    rng(seed, 'twister');
    noise_tab = randn(max_steps, 5) .* noise_std.';
    rng(rng_saved);
else
    noise_tab = zeros(1, 5);
end

wcfg = struct();
wcfg.inner_fn = ctrl_fn;
wcfg.noise_std = noise_std;
wcfg.noise_seed = seed;
wcfg.noise_tab = noise_tab;
wcfg.has_noise = any(noise_std > 0);
wcfg.delay_steps = d;
wcfg.compensate = compensate && d > 0;
wcfg.u_init = u_init;
wcfg.Ts = Ts;
wcfg.R_star = R_star;
wcfg.params = params;

ctrl_state_w = struct();
ctrl_state_w.inner = ctrl_state0;
ctrl_state_w.k = 0;
ctrl_state_w.queue = repmat(u_init, 1, d);

ctrl_fn_w = @(x5, u_prev, t, st) wrapped_step(x5, u_prev, t, st, wcfg);
end

function [u_out, st, info] = wrapped_step(x5, u_prev, t, st, wcfg)
st.k = st.k + 1;

% 1) Measurement noise (true state x5 is untouched for plant/evaluation)
x_meas = double(x5(:));
if wcfg.has_noise
    kk = min(st.k, size(wcfg.noise_tab, 1));
    n_k = wcfg.noise_tab(kk, :).';
    x_meas = x_meas + n_k;
    x_meas(5) = atan2(sin(x_meas(5)), cos(x_meas(5)));
else
    n_k = zeros(5, 1);
end

d = wcfg.delay_steps;
if d == 0
    % Exact pass-through when there is no delay
    [u_out, st.inner, info] = wcfg.inner_fn(x_meas, u_prev, t, st.inner);
else
    if wcfg.compensate
        [x_in, u_in] = predict_over_queue(x_meas, u_prev, st.queue, wcfg);
        t_in = t + d * wcfg.Ts;
    else
        x_in = x_meas;
        u_in = u_prev;
        t_in = t;
    end
    [u_new, st.inner, info] = wcfg.inner_fn(x_in, u_in, t_in, st.inner);
    % Release the oldest queued command, enqueue the new one
    u_out = st.queue(:, 1);
    st.queue = [st.queue(:, 2:end), double(u_new(:))];
end

if ~isstruct(info)
    info = struct();
end
info.meas_noise = n_k;
info.delay_steps = d;
info.compensated = wcfg.compensate;
end

function [x_hat, u_last] = predict_over_queue(x_meas, u_prev, queue, wcfg)
% Propagate the measured state through the nominal model over the commands
% that will be applied before the new command takes effect.
x_hat = x_meas;
u_last = double(u_prev(:));
for j = 1:size(queue, 2)
    u_last = apply_actuator_limits(queue(:, j), u_last, wcfg.params, wcfg.Ts);
    x_hat = nmpc_disc_step(x_hat, u_last, wcfg.Ts, wcfg.R_star);
end
x_hat(5) = atan2(sin(x_hat(5)), cos(x_hat(5)));
end

function val = get_opt(opts, field, default_val)
if isfield(opts, field) && ~isempty(opts.(field))
    val = opts.(field);
else
    val = default_val;
end
end
