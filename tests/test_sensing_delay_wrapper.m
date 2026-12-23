function tests = test_sensing_delay_wrapper
%TEST_SENSING_DELAY_WRAPPER Verification suite for eval/wrap_sensing_delay.m (Exp 10).
% Checks: exact pass-through at zero noise/zero delay (bit-identical closed-loop
% trajectories), delay queue semantics, seeded noise reproducibility / scale /
% global-RNG isolation, model-based delay compensation, and input validation.
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
root = fileparts(fileparts(mfilename('fullpath')));
previous = path;
addpath(fullfile(root, 'config'), fullfile(root, 'models'), ...
        fullfile(root, 'eval'), fullfile(root, 'controllers'), ...
        fullfile(root, 'controllers', 'generated'));
testCase.TestData.cleanup = onCleanup(@() path(previous));
testCase.TestData.root = root;
testCase.TestData.params = load_vehicle_params();
spec = jsondecode(fileread(fullfile(root, 'config', 'equilibrium_spec.json')));
testCase.TestData.eq = spec.nominal.drift;
end

function testPassThroughIsBitIdentical(testCase)
% noise_std = 0 and delay_steps = 0 must not change a single bit of the run.
eq = testCase.TestData.eq;
p = testCase.TestData.params;
x0 = double(eq.x5_star(:));
x0(4) = 3.0;                                    % Exp 4B outer +3 m start
sim_opts = struct('T_sim', 3.0, 'R_star', double(eq.R_m), ...
    'u_init', double(eq.u_star(:)), 'warmup_calls', 2);

builders = {@() lqr_controller('5d'), @() linear_mpc(struct())};
for i = 1:numel(builders)
    [fn, st] = builders{i}();
    s_ref = run_closed_loop_sim(x0, fn, st, p, sim_opts);
    [fw, sw] = wrap_sensing_delay(fn, st, struct('u_init', double(eq.u_star(:))));
    s_wr = run_closed_loop_sim(x0, fw, sw, p, sim_opts);
    verifyEqual(testCase, s_wr.x, s_ref.x);
    verifyEqual(testCase, s_wr.delta_applied_rad, s_ref.delta_applied_rad);
    verifyEqual(testCase, s_wr.Fx_r_applied_N, s_ref.Fx_r_applied_N);
end
end

function testDelayQueueShiftsCommands(testCase)
% Command computed at call k must be released at call k + d; the first d
% released commands are u_init.
u_init = [0.5; 100.0];
for d = 1:3
    [fw, sw] = wrap_sensing_delay(@counter_ctrl, struct('k', 1), ...
        struct('delay_steps', d, 'u_init', u_init));
    n = 8;
    out = zeros(2, n);
    for k = 1:n
        [out(:, k), sw] = fw(zeros(5, 1), [0; 0], 0.0, sw);
    end
    verifyEqual(testCase, out(:, 1:d), repmat(u_init, 1, d));
    expected = [(1:(n - d)) * 1e-3; 3000 + 10 * (1:(n - d))];
    verifyEqual(testCase, out(:, (d + 1):n), expected, 'AbsTol', 1e-12);
end
end

function testNoiseReproducibleScaledAndIsolated(testCase)
ns = [0.1; 0.2; 0.01; 0.5; 0.02];
n = 4000;
rng(12345, 'twister');
rng_before = rng;
NA = collect_noise(ns, 7, n);
NB = collect_noise(ns, 7, n);
NC = collect_noise(ns, 8, n);
rng_after = rng;
verifyEqual(testCase, NA, NB);                         % same seed -> identical
verifyGreaterThan(testCase, max(abs(NA(:) - NC(:))), 0); % different seed -> different
verifyEqual(testCase, rng_after.State, rng_before.State); % global RNG untouched
ratio = std(NA, 0, 2) ./ ns;
verifyLessThan(testCase, max(abs(ratio - 1)), 0.08);   % 4000 samples: ~2% sampling error
verifyLessThan(testCase, max(abs(mean(NA, 2) ./ ns)), 0.08);
end

function testCompensationUsesNominalPrediction(testCase)
% With compensation, the inner controller must receive the measured state
% propagated through nmpc_disc_step over the rate/amplitude-limited queue.
eq = testCase.TestData.eq;
p = testCase.TestData.params;
u_star = double(eq.u_star(:));
x5 = double(eq.x5_star(:)) + [0.2; -0.3; 0.05; 0.4; 0.01];
q1 = u_star + [deg2rad(0.5); 200];                     % within one-step rate limits
d = 2;
[fw, sw] = wrap_sensing_delay(@recorder_ctrl, struct('x_in', [], 'u_in', []), ...
    struct('delay_steps', d, 'compensate', true, 'u_init', q1, ...
    'Ts', 0.02, 'R_star', double(eq.R_m), 'params', p));
[u_out, sw] = fw(x5, u_star, 0.0, sw);
verifyEqual(testCase, u_out, q1);
u1 = apply_actuator_limits(q1, u_star, p, 0.02);
x1 = nmpc_disc_step(x5, u1, 0.02, double(eq.R_m));
u2 = apply_actuator_limits(q1, u1, p, 0.02);
x2 = nmpc_disc_step(x1, u2, 0.02, double(eq.R_m));
verifyEqual(testCase, sw.inner.x_in, x2, 'AbsTol', 1e-12);
verifyEqual(testCase, sw.inner.u_in, u2, 'AbsTol', 1e-12);
end

function testInputValidation(testCase)
f = @(x5, u, t, s) deal([0; 0], s, struct());
verifyError(testCase, @() wrap_sensing_delay(f, struct(), struct('delay_steps', -1)), ...
    'wrap_sensing_delay:BadDelay');
verifyError(testCase, @() wrap_sensing_delay(f, struct(), struct('delay_steps', 1.5)), ...
    'wrap_sensing_delay:BadDelay');
verifyError(testCase, @() wrap_sensing_delay(f, struct(), struct('noise_std', [1; 2])), ...
    'wrap_sensing_delay:BadNoise');
verifyError(testCase, @() wrap_sensing_delay(f, struct(), struct('noise_std', -ones(5, 1))), ...
    'wrap_sensing_delay:BadNoise');
end

% ---- helpers ---------------------------------------------------------------
function [u, s, info] = counter_ctrl(~, ~, ~, s)
u = [s.k * 1e-3; 3000 + 10 * s.k];
s.k = s.k + 1;
info = struct('status', 0);
end

function [u, s, info] = recorder_ctrl(x5, u_prev, ~, s)
s.x_in = x5;
s.u_in = u_prev;
u = u_prev;
info = struct('status', 0);
end

function N = collect_noise(ns, seed, n)
f = @(x5, u, t, s) deal([0; 0], s, struct());
[fw, sw] = wrap_sensing_delay(f, struct(), struct('noise_std', ns, 'noise_seed', seed, ...
    'max_steps', n));
N = zeros(5, n);
for k = 1:n
    [~, sw, info] = fw(zeros(5, 1), [0; 0], 0.0, sw);
    N(:, k) = info.meas_noise;
end
end
