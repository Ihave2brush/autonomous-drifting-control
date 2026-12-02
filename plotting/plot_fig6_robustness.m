function [fig, out_paths] = plot_fig6_robustness(varargin)
%PLOT_FIG6_ROBUSTNESS Render IEEE Fig. 6: 4-Controller Friction Robustness (Exp 6A/6B/6C).
%   Double-column IEEE figure (7.16 in width x 4.75 in height), 2x3 layout:
%     (a) Left (spans 2 rows): Exp 6A constant mu_scale steady-state e_r RMSE
%         across {0.70, 0.85, 0.95, 1.00, 1.05, 1.15}, marking NMPC's 0.70 early
%         exit (t=3.2 s) and RL-DR-Hist's 0.85 recovery (0.058 m).
%     (b) Middle column: Exp 6B mid-run low-mu patch [6.0, 7.5] s (mu=0.70)
%         showing e_r(t) [m] (top) and beta(t) [deg] (bottom).
%     (c) Right column: Exp 6C-2 pure rear-axle -50% pothole drop [6.0, 6.3] s
%         showing e_r(t) [m] (top) and beta(t) [deg] (bottom).

p = inputParser;
addParameter(p, 'Visible', 'off', @(s) ischar(s) || isstring(s));
addParameter(p, 'OutputPath', '/data/autonomous-drifting/results/ieee_figures/fig6_robustness.pdf', @(s) ischar(s) || isstring(s));
addParameter(p, 'LqrDir',  '/data/autonomous-drifting/results/exp04_lqr', @(s) ischar(s) || isstring(s));
addParameter(p, 'LmpcDir', '/data/autonomous-drifting/results/exp05_linear_mpc', @(s) ischar(s) || isstring(s));
addParameter(p, 'NmpcDir', '/data/autonomous-drifting/results/exp06_nmpc', @(s) ischar(s) || isstring(s));
addParameter(p, 'RlDir',   '/data/autonomous-drifting/results/exp07_rl', @(s) ischar(s) || isstring(s));
addParameter(p, 'EqSpecPath', '/data/autonomous-drifting/config/equilibrium_spec.json', @(s) ischar(s) || isstring(s));
addParameter(p, 'ExportPNG', true, @islogical);
parse(p, varargin{:});

style = ieee_plot_style();

eq = jsondecode(fileread(char(p.Results.EqSpecPath)));
beta_star_deg = eq.nominal.drift.beta_deg;

% Load frozen summary JSONs for Exp 6A
lqr_sum  = jsondecode(fileread(fullfile(char(p.Results.LqrDir),  'lqr_tier1_summary.json')));
lmpc_sum = jsondecode(fileread(fullfile(char(p.Results.LmpcDir), 'lmpc_tier1_summary.json')));
nmpc_sum = jsondecode(fileread(fullfile(char(p.Results.NmpcDir), 'nmpc_tier2_summary.json')));
rl_sum   = jsondecode(fileread(fullfile(char(p.Results.RlDir),   'rl_tier3_summary.json')));

mu_vals = [0.70, 0.85, 0.95, 1.00, 1.05, 1.15];
[er_lqr,  surv_lqr,  ~,      ~]    = extract_exp6a(lqr_sum.exp06a_lqr5);
[er_lmpc, surv_lmpc, ~,      ~]    = extract_exp6a(lmpc_sum.exp06a);
[er_nmpc, surv_nmpc, t_nmpc, ~]    = extract_exp6a(nmpc_sum.exp06a);
[er_rl,   surv_rl,   ~,      v_rl] = extract_exp6a(rl_sum.ablations.RL_DR_Hist.exp06a);

er_all   = {er_lqr, er_lmpc, er_nmpc, er_rl};
surv_all = {surv_lqr, surv_lmpc, surv_nmpc, surv_rl};

% Load Exp 6B and Exp 6C-2 (rear_axle_drop) timeseries CSVs
d6b = { ...
    readtable(fullfile(char(p.Results.LqrDir),  'LQR-5D_6B_mu_drop_070_timeseries.csv')), ...
    readtable(fullfile(char(p.Results.LmpcDir), 'Linear-MPC_6B_mu_drop_070_timeseries.csv')), ...
    readtable(fullfile(char(p.Results.NmpcDir), 'NMPC_6B_mu_drop_070_timeseries.csv')), ...
    readtable(fullfile(char(p.Results.RlDir),   'RL-DR-Hist_6B_mu_drop_070_timeseries.csv'))};

d6c = { ...
    readtable(fullfile(char(p.Results.LqrDir),  'LQR-5D_6C_rear_axle_drop_timeseries.csv')), ...
    readtable(fullfile(char(p.Results.LmpcDir), 'Linear-MPC_6C_rear_axle_drop_timeseries.csv')), ...
    readtable(fullfile(char(p.Results.NmpcDir), 'NMPC_6C_rear_axle_drop_timeseries.csv')), ...
    readtable(fullfile(char(p.Results.RlDir),   'RL-DR-Hist_6C_rear_axle_drop_timeseries.csv'))};

ctrl_names  = {'LQR-5D', 'Linear MPC', 'NMPC', 'RL-DR-Hist'};
ctrl_colors = {style.colors.lqr, style.colors.linear_mpc, style.colors.nmpc, style.colors.rl};
ctrl_ls     = {'-', '--', '-.', '-'};
ctrl_mk     = {'o', 's', '^', 'd'};
ctrl_lw     = [1.20, 1.30, 1.35, 1.45];

% -------------------------------------------------------------------------
% Create IEEE Double-Column Figure (7.16 in x 4.75 in)
% -------------------------------------------------------------------------
fig_width  = style.width_double;
fig_height = 4.75;
fig = figure('Visible', char(p.Results.Visible), 'Color', 'w', ...
    'Units', 'inches', 'Position', [1, 1, fig_width, fig_height], ...
    'PaperUnits', 'inches', 'PaperSize', [fig_width, fig_height], ...
    'PaperPosition', [0, 0, fig_width, fig_height]);

tlo = tiledlayout(fig, 2, 7, 'TileSpacing', 'compact', 'Padding', 'compact');

% =========================================================================
% Panel (a): Exp 6A Constant mu_scale Sweep (spans left 3 cols, 2 rows)
% =========================================================================
ax_a = nexttile(tlo, 1, [2, 3]);
hold(ax_a, 'on');

% Subtle nominal recovery threshold band (e_r <= 0.50 m)
patch(ax_a, [0.66, 1.19, 1.19, 0.66], [0, 0, 0.50, 0.50], [0.92, 0.96, 0.94], ...
    'EdgeColor', 'none', 'FaceAlpha', 0.65, 'HandleVisibility', 'off');
yline(ax_a, 0.50, '--', 'Color', [0.35, 0.55, 0.45], 'LineWidth', 0.85, 'HandleVisibility', 'off');
text(ax_a, 0.675, 0.57, '0.50 m recovery band', 'FontName', style.font_family, 'FontSize', 7.3, ...
    'Color', [0.22, 0.45, 0.34], 'HorizontalAlignment', 'left');

xline(ax_a, 1.00, ':', 'Color', style.colors.reference, 'LineWidth', 0.8, 'HandleVisibility', 'off');

h_leg = gobjects(1, 5);
h_leg(1) = plot(ax_a, NaN, NaN, ':', 'Color', style.colors.reference, 'LineWidth', 1.0);

for ci = 1:4
    yv = er_all{ci};
    sv = surv_all{ci};
    h_leg(ci + 1) = plot(ax_a, mu_vals(sv), yv(sv), ...
        'LineStyle', ctrl_ls{ci}, 'Color', ctrl_colors{ci}, ...
        'LineWidth', ctrl_lw(ci), 'Marker', ctrl_mk{ci}, ...
        'MarkerSize', 4.8, 'MarkerFaceColor', 'w', 'MarkerIndices', 1:sum(sv));
end

% Mark NMPC early exit at mu_scale = 0.70 with open X + dotted connector
if ~surv_nmpc(1)
    y_exit_marker = 4.25;
    plot(ax_a, [0.70, 0.85], [y_exit_marker, er_nmpc(2)], ':', ...
        'Color', style.colors.nmpc, 'LineWidth', 1.0, 'HandleVisibility', 'off');
    plot(ax_a, 0.70, y_exit_marker, 'x', 'Color', style.colors.warning, ...
        'MarkerSize', 8.5, 'LineWidth', 1.8, 'HandleVisibility', 'off');
    plot(ax_a, 0.70, y_exit_marker, 'o', 'Color', style.colors.nmpc, ...
        'MarkerSize', 9.0, 'LineWidth', 1.1, 'HandleVisibility', 'off');
    text(ax_a, 0.735, 4.25, sprintf('NMPC exit\n(|e_r|>6m, t=%.1fs)', t_nmpc(1)), ...
        'FontName', style.font_family, 'FontSize', 7.5, 'Color', style.colors.warning, ...
        'VerticalAlignment', 'middle', 'FontWeight', 'bold', ...
        'BackgroundColor', [1 1 1 0.85], 'Margin', 1.5);
end

% Highlight RL-DR-Hist at mu_scale = 0.85 including physical speed adaptation V RMSE (#7)
plot(ax_a, 0.85, er_rl(2), 'd', 'Color', style.colors.rl, ...
    'MarkerFaceColor', style.colors.rl, 'MarkerSize', 5.8, 'HandleVisibility', 'off');
text(ax_a, 0.672, 0.21, sprintf('RL @ 0.85: %.3f m\n(V RMSE %.2f m/s)', er_rl(2), v_rl(2)), ...
    'FontName', style.font_family, 'FontSize', 6.5, 'Color', style.colors.rl, ...
    'HorizontalAlignment', 'left', 'VerticalAlignment', 'middle', 'FontWeight', 'bold', ...
    'BackgroundColor', [1 1 1 0.84], 'Margin', 0.8);

xlim(ax_a, [0.66, 1.19]);
ylim(ax_a, [0, 4.65]);
xticks(ax_a, [0.70, 0.85, 1.00, 1.15]);
xticklabels(ax_a, {'0.70', '0.85', '1.00', '1.15'});
xlabel(ax_a, 'Friction Scale \mu / \mu_{nom}');
ylabel(ax_a, 'Steady-State e_r RMSE [m]');
title(ax_a, '(a) Exp 6A: Constant \mu Mismatch');
style.format_axes(ax_a);
set(ax_a, 'FontSize', 8.0);
set(ax_a.Title, 'FontSize', 8.5);

% =========================================================================
% Panel (b): Exp 6B Mid-Run Low-mu Patch [6.0, 7.5] s (middle 2 cols)
% =========================================================================
ax_b1 = nexttile(tlo, 4, [1, 2]);
hold(ax_b1, 'on');
shade_window(ax_b1, 6.0, 7.5, [-1.8, 4.3], [0.95, 0.90, 0.88]);
yline(ax_b1, 0.0, ':', 'Color', style.colors.reference, 'LineWidth', 0.9);
for ci = 1:4
    plot(ax_b1, d6b{ci}.t_s, d6b{ci}.e_r_m, 'LineStyle', ctrl_ls{ci}, ...
        'Color', ctrl_colors{ci}, 'LineWidth', ctrl_lw(ci));
end
text(ax_b1, 6.75, 3.92, '\mu=0.70', 'FontName', style.font_family, 'FontSize', 7.2, ...
    'Color', style.colors.warning, 'HorizontalAlignment', 'center', 'FontWeight', 'bold');
xlim(ax_b1, [4, 17]);
ylim(ax_b1, [-1.8, 4.3]);
ylabel(ax_b1, 'e_r [m]');
set(ax_b1, 'XTickLabel', []);
title(ax_b1, '(b) Exp 6B: Patch (6-7.5 s)');
style.format_axes(ax_b1);
set(ax_b1, 'FontSize', 8.0);
set(ax_b1.Title, 'FontSize', 8.5);

ax_b2 = nexttile(tlo, 11, [1, 2]);
hold(ax_b2, 'on');
shade_window(ax_b2, 6.0, 7.5, [-21.5, -8.5], [0.95, 0.90, 0.88]);
yline(ax_b2, beta_star_deg, ':', 'Color', style.colors.reference, 'LineWidth', 0.9);
for ci = 1:4
    plot(ax_b2, d6b{ci}.t_s, d6b{ci}.beta_deg, 'LineStyle', ctrl_ls{ci}, ...
        'Color', ctrl_colors{ci}, 'LineWidth', ctrl_lw(ci));
end
xlim(ax_b2, [4, 17]);
ylim(ax_b2, [-21.5, -8.5]);
xlabel(ax_b2, 'Time t [s]');
ylabel(ax_b2, '\beta [deg]');
style.format_axes(ax_b2);
set(ax_b2, 'FontSize', 8.0);

% =========================================================================
% Panel (c): Exp 6C-2 Pure Rear-Axle -50% Drop [6.0, 6.3] s (right 2 cols)
% =========================================================================
ax_c1 = nexttile(tlo, 6, [1, 2]);
hold(ax_c1, 'on');
shade_window(ax_c1, 6.0, 6.3, [-1.0, 1.5], [0.95, 0.90, 0.88]);
yline(ax_c1, 0.0, ':', 'Color', style.colors.reference, 'LineWidth', 0.9);
for ci = 1:4
    plot(ax_c1, d6c{ci}.t_s, d6c{ci}.e_r_m, 'LineStyle', ctrl_ls{ci}, ...
        'Color', ctrl_colors{ci}, 'LineWidth', ctrl_lw(ci));
end
text(ax_c1, 6.45, 1.32, '\mu_r=0.50', 'FontName', style.font_family, 'FontSize', 7.2, ...
    'Color', style.colors.warning, 'HorizontalAlignment', 'left', 'FontWeight', 'bold');
xlim(ax_c1, [5, 14]);
ylim(ax_c1, [-1.0, 1.5]);
ylabel(ax_c1, 'e_r [m]');
set(ax_c1, 'XTickLabel', []);
title(ax_c1, '(c) Exp 6C-2: Rear Drop');
style.format_axes(ax_c1);
set(ax_c1, 'FontSize', 8.0);
set(ax_c1.Title, 'FontSize', 8.5);

ax_c2 = nexttile(tlo, 13, [1, 2]);
hold(ax_c2, 'on');
shade_window(ax_c2, 6.0, 6.3, [-19.5, -10.5], [0.95, 0.90, 0.88]);
yline(ax_c2, beta_star_deg, ':', 'Color', style.colors.reference, 'LineWidth', 0.9);
for ci = 1:4
    plot(ax_c2, d6c{ci}.t_s, d6c{ci}.beta_deg, 'LineStyle', ctrl_ls{ci}, ...
        'Color', ctrl_colors{ci}, 'LineWidth', ctrl_lw(ci));
end
xlim(ax_c2, [5, 14]);
ylim(ax_c2, [-19.5, -10.5]);
xlabel(ax_c2, 'Time t [s]');
ylabel(ax_c2, '\beta [deg]');
style.format_axes(ax_c2);
set(ax_c2, 'FontSize', 8.0);

% Shared horizontal legend docked cleanly at the top
leg_labels = [{'Equilibrium / Ref.'}, ctrl_names];
lgd = legend(h_leg, leg_labels, 'Orientation', 'horizontal');
lgd.Layout.Tile = 'north';
style.format_legend(lgd);
set(lgd, 'FontSize', 8.0, 'NumColumns', 5);

[pdf_out, png_out] = export_ieee_fig(fig, char(p.Results.OutputPath), ...
    'ExportPNG', p.Results.ExportPNG, 'Resolution', 300, ...
    'ContentType', 'vector', 'BackgroundColor', 'white');
out_paths.pdf = pdf_out;
out_paths.png = png_out;
end

function shade_window(ax, t0, t1, yl, rgb)
patch(ax, [t0, t1, t1, t0], [yl(1), yl(1), yl(2), yl(2)], rgb, ...
    'EdgeColor', 'none', 'FaceAlpha', 0.80, 'HandleVisibility', 'off');
end

function [er_vec, surv_vec, t_term_vec, v_vec] = extract_exp6a(cases)
n = numel(cases);
er_vec     = nan(1, n);
v_vec      = nan(1, n);
surv_vec   = false(1, n);
t_term_vec = nan(1, n);
for k = 1:n
    c = cases(k);
    surv_vec(k) = logical(c.recovery_and_survival.survived);
    if surv_vec(k) && ~isempty(c.path_tracking.e_r_rmse_m)
        er_vec(k) = double(c.path_tracking.e_r_rmse_m);
    end
    if surv_vec(k) && ~isempty(c.attitude_and_speed_tracking.V_rmse_m_s)
        v_vec(k) = double(c.attitude_and_speed_tracking.V_rmse_m_s);
    end
    if ~isempty(c.recovery_and_survival.termination_time_s)
        t_term_vec(k) = double(c.recovery_and_survival.termination_time_s);
    end
end
end
