function [fig, out_paths] = plot_fig3_circle_correction(varargin)
%PLOT_FIG3_CIRCLE_CORRECTION Render IEEE Fig. 3: Exp 4B Radial Path Recovery.
%   Single-column IEEE figure (3.5 in width x 4.65 in height):
%     (a) Planar trajectory (X, Y) for e_r0 = +3.0 m & -3.0 m showing
%         LQR-3D (permanent circle-center drift) vs LQR-5D and Linear MPC
%         (precise convergence to target circle R* = 25 m).
%     (b) Radial tracking error e_r(t) time series with +/-0.50 m recovery band.
%
%   Data Sources:
%     - Searches results/exp04_lqr/ and results/exp05_linear_mpc/ for Exp 4B
%       timeseries CSVs (4B_outer_p3m, 4B_inner_m3m).
%     - Falls back to synthetic smoke-test trajectories if results are not yet ready.

p = inputParser;
addParameter(p, 'Visible', 'off', @(s) ischar(s) || isstring(s));
addParameter(p, 'OutputPath', '/data/autonomous-drifting/results/ieee_figures/fig3_circle_correction.pdf', @(s) ischar(s) || isstring(s));
addParameter(p, 'LqrDir', '/data/autonomous-drifting/results/exp04_lqr', @(s) ischar(s) || isstring(s));
addParameter(p, 'LmpcDir', '/data/autonomous-drifting/results/exp05_linear_mpc', @(s) ischar(s) || isstring(s));
addParameter(p, 'ProtocolPath', '/data/autonomous-drifting/config/test_protocol.json', @(s) ischar(s) || isstring(s));
addParameter(p, 'ExportPNG', true, @islogical);
parse(p, varargin{:});

style = ieee_plot_style();

% Read R* and e_r recovery tolerance from test_protocol.json
R_star = 25.0;
er_tol = 0.50;
if exist(char(p.Results.ProtocolPath), 'file') == 2
    tp = jsondecode(fileread(char(p.Results.ProtocolPath)));
    if isfield(tp, 'skidpad') && isfield(tp.skidpad, 'R_star')
        R_star = tp.skidpad.R_star;
    end
    if isfield(tp, 'recovery_band') && isfield(tp.recovery_band, 'e_r_m')
        er_tol = tp.recovery_band.e_r_m;
    end
end

% Load Exp 4B trajectories (outer +3 m and inner -3 m)
lqr_dir = char(p.Results.LqrDir);
lmpc_dir = char(p.Results.LmpcDir);

d_3d_p3   = find_ts(lqr_dir,  {'LQR-3D', 'LQR_3D', 'lqr3d'}, {'4B_outer', 'p3m'});
d_5d_p3   = find_ts(lqr_dir,  {'LQR-5D', 'LQR_5D', 'lqr5d'}, {'4B_outer', 'p3m'});
d_lmpc_p3 = find_ts(lmpc_dir, {'Linear-MPC', 'Linear_MPC', 'LMPC', 'lmpc'}, {'4B_outer', 'p3m'});

d_3d_m3   = find_ts(lqr_dir,  {'LQR-3D', 'LQR_3D', 'lqr3d'}, {'4B_inner', 'm3m'});
d_5d_m3   = find_ts(lqr_dir,  {'LQR-5D', 'LQR_5D', 'lqr5d'}, {'4B_inner', 'm3m'});
d_lmpc_m3 = find_ts(lmpc_dir, {'Linear-MPC', 'Linear_MPC', 'LMPC', 'lmpc'}, {'4B_inner', 'm3m'});

is_real = ~isempty(d_5d_p3) && ~isempty(d_lmpc_p3);
if ~is_real
    fprintf('[plot_fig3_circle_correction] Exp 4B CSVs not yet available; using smoke-test data.\n');
    [d_3d_p3, d_5d_p3, d_lmpc_p3] = make_dummy_4b(R_star, +3.0);
    [d_3d_m3, d_5d_m3, d_lmpc_m3] = make_dummy_4b(R_star, -3.0);
end

% -------------------------------------------------------------------------
% Create IEEE Single-Column Figure (3.5 in x 4.65 in)
% -------------------------------------------------------------------------
fig_width = style.width_single;
fig_height = 4.65;
fig = figure('Visible', char(p.Results.Visible), 'Color', 'w', ...
    'Units', 'inches', 'Position', [1, 1, fig_width, fig_height], ...
    'PaperUnits', 'inches', 'PaperSize', [fig_width, fig_height], ...
    'PaperPosition', [0, 0, fig_width, fig_height]);

tlo = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

% =========================================================================
% Subplot (a): Planar (X, Y) Trajectory (e_r0 = +3.0 m highlighted)
% =========================================================================
ax1 = nexttile(tlo, 1);
hold(ax1, 'on');

th = linspace(0, 2*pi, 361);
plot(ax1, R_star*cos(th), R_star*sin(th), '--', 'Color', style.colors.reference, ...
    'LineWidth', style.linewidth_ref, 'DisplayName', sprintf('Target R^*=%.0fm', R_star));

if ~isempty(d_3d_p3)
    plot(ax1, d_3d_p3.X_m, d_3d_p3.Y_m, '-.', 'Color', style.colors.lqr_3d, ...
        'LineWidth', style.linewidth_main, 'DisplayName', 'LQR-3D');
end
plot(ax1, d_5d_p3.X_m, d_5d_p3.Y_m, '-', 'Color', style.colors.lqr, ...
    'LineWidth', style.linewidth_main, 'DisplayName', 'LQR-5D');
plot(ax1, d_lmpc_p3.X_m, d_lmpc_p3.Y_m, '--', 'Color', style.colors.linear_mpc, ...
    'LineWidth', style.linewidth_main, 'DisplayName', 'Linear MPC');

% Mark start position
plot(ax1, d_5d_p3.X_m(1), d_5d_p3.Y_m(1), 'ko', 'MarkerFaceColor', style.colors.warning, ...
    'MarkerSize', 5.0, 'DisplayName', 'Start (+3 m)');

axis(ax1, 'equal');
xlim(ax1, [-30, 32]);
ylim(ax1, [-28, 28]);
xlabel(ax1, 'X [m]');
ylabel(ax1, 'Y [m]');
if is_real
    title(ax1, '(a) Planar Trajectory (e_{r,0} = +3.0 m)');
else
    title(ax1, '(a) Planar Trajectory [SMOKE PLACEHOLDER]');
end
lgd1 = legend(ax1, 'Location', 'north');
style.format_legend(lgd1);
set(lgd1, 'FontSize', 6.8, 'NumColumns', 1);
% Center legend neatly inside the empty circular interior (r < 22 m)
drawnow;
ax_pos = ax1.Position;
lgd_pos = lgd1.Position;
lgd1.Position = [ax_pos(1) + (ax_pos(3) - lgd_pos(3))/2, ...
                 ax_pos(2) + (ax_pos(4) - lgd_pos(4))/2, ...
                 lgd_pos(3), lgd_pos(4)];
style.format_axes(ax1);

% =========================================================================
% Subplot (b): Radial Error e_r(t) for e_r0 = +3.0 m & -3.0 m
% =========================================================================
ax2 = nexttile(tlo, 2);
hold(ax2, 'on');

% Recovery band +/-0.50 m
patch(ax2, [0, 20, 20, 0], [-er_tol, -er_tol, er_tol, er_tol], ...
    [0.90 0.96 0.92], 'EdgeColor', 'none', 'HandleVisibility', 'off');
yline(ax2, 0, '--', 'Color', style.colors.reference, 'LineWidth', 0.9, 'HandleVisibility', 'off');

% Plot +3.0 m (solid/dash-dot) and -3.0 m (same colors)
if ~isempty(d_3d_p3)
    plot(ax2, d_3d_p3.t_s, d_3d_p3.e_r_m, '-.', 'Color', style.colors.lqr_3d, ...
        'LineWidth', style.linewidth_main, 'DisplayName', 'LQR-3D');
end
if ~isempty(d_3d_m3)
    plot(ax2, d_3d_m3.t_s, d_3d_m3.e_r_m, '-.', 'Color', style.colors.lqr_3d, ...
        'LineWidth', style.linewidth_main, 'HandleVisibility', 'off');
end

plot(ax2, d_5d_p3.t_s, d_5d_p3.e_r_m, '-', 'Color', style.colors.lqr, ...
    'LineWidth', style.linewidth_main, 'DisplayName', 'LQR-5D');
if ~isempty(d_5d_m3)
    plot(ax2, d_5d_m3.t_s, d_5d_m3.e_r_m, '-', 'Color', style.colors.lqr, ...
        'LineWidth', style.linewidth_main, 'HandleVisibility', 'off');
end

plot(ax2, d_lmpc_p3.t_s, d_lmpc_p3.e_r_m, '--', 'Color', style.colors.linear_mpc, ...
    'LineWidth', style.linewidth_main, 'DisplayName', 'Linear MPC');
if ~isempty(d_lmpc_m3)
    plot(ax2, d_lmpc_m3.t_s, d_lmpc_m3.e_r_m, '--', 'Color', style.colors.linear_mpc, ...
        'LineWidth', style.linewidth_main, 'HandleVisibility', 'off');
end

xlim(ax2, [0, 20]);
ylim(ax2, [-6.5, 6.5]);
xlabel(ax2, 'Time t [s]');
ylabel(ax2, 'Radial error e_r [m]');
title(ax2, '(b) Radial Error Convergence (e_{r,0} = \pm3.0 m)');
lgd2 = legend(ax2, 'Location', 'northeast');
style.format_legend(lgd2);
set(lgd2, 'FontSize', 7.0);
style.format_axes(ax2);

% Export
[pdf_out, png_out] = export_ieee_fig(fig, char(p.Results.OutputPath), ...
    'ExportPNG', p.Results.ExportPNG, 'Resolution', 300, ...
    'ContentType', 'vector', 'BackgroundColor', 'white');
out_paths.pdf = pdf_out;
out_paths.png = png_out;
end

function tbl = find_ts(root_dir, ctrl_tokens, case_tokens)
tbl = [];
if ~exist(root_dir, 'dir'), return; end
files = dir(fullfile(root_dir, '**', '*_timeseries.csv'));
for k = 1:numel(files)
    fn = files(k).name;
    match_ctrl = any(cellfun(@(c) contains(fn, c, 'IgnoreCase', true), ctrl_tokens));
    match_case = any(cellfun(@(c) contains(fn, c, 'IgnoreCase', true), case_tokens));
    if match_ctrl && match_case
        tbl = readtable(fullfile(files(k).folder, fn));
        return;
    end
end
end

function [d3d, d5d, dlmpc] = make_dummy_4b(R_star, er0)
t = (0:0.02:20)';
th = 0.600 * t;
er_3d = er0 + 0.18 * t;
er_5d = er0 * exp(-0.45 * t) .* cos(0.3 * t);
er_lm = er0 * exp(-0.55 * t) .* cos(0.25 * t);

d3d = table(t, (R_star + er_3d).*cos(th), (R_star + er_3d).*sin(th), er_3d, ...
    'VariableNames', {'t_s', 'X_m', 'Y_m', 'e_r_m'});
d5d = table(t, (R_star + er_5d).*cos(th), (R_star + er_5d).*sin(th), er_5d, ...
    'VariableNames', {'t_s', 'X_m', 'Y_m', 'e_r_m'});
dlmpc = table(t, (R_star + er_lm).*cos(th), (R_star + er_lm).*sin(th), er_lm, ...
    'VariableNames', {'t_s', 'X_m', 'Y_m', 'e_r_m'});
end
