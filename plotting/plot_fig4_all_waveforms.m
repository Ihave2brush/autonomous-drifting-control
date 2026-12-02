function [fig, out_paths] = plot_fig4_all_waveforms(varargin)
%PLOT_FIG4_ALL_WAVEFORMS Render IEEE Fig. 4: 4-Controller Closed-Loop Waveforms.
%   Double-column IEEE figure (7.16 in width x 6.10 in height), 5x2 layout:
%     Left column:  (a) Exp 4B radial offset recovery (e_r0 = +3.0 m)
%     Right column: (b) Exp 5B mid-run impulse disturbance (B1 spin-aggravate, t = 5 s)
%     Rows: beta [deg], r [rad/s], e_r [m], delta [deg], Fx_r [kN]
%     Colors (fixed Okabe-Ito palette):
%       Equilibrium: #222222 dashed
%       LQR-5D:      #0072B2 solid
%       Linear MPC:  #E69F00 dashed
%       NMPC:        #009E73 dash-dot
%       RL-DR-Hist:  #CC79A7 solid
%       Limits:      #D55E00 dotted

p = inputParser;
addParameter(p, 'Visible', 'off', @(s) ischar(s) || isstring(s));
addParameter(p, 'OutputPath', '/data/autonomous-drifting/results/ieee_figures/fig4_all_waveforms.pdf', @(s) ischar(s) || isstring(s));
addParameter(p, 'LqrDir', '/data/autonomous-drifting/results/exp04_lqr', @(s) ischar(s) || isstring(s));
addParameter(p, 'LmpcDir', '/data/autonomous-drifting/results/exp05_linear_mpc', @(s) ischar(s) || isstring(s));
addParameter(p, 'NmpcDir', '/data/autonomous-drifting/results/exp06_nmpc', @(s) ischar(s) || isstring(s));
addParameter(p, 'RlDir', '/data/autonomous-drifting/results/exp07_rl', @(s) ischar(s) || isstring(s));
addParameter(p, 'EqSpecPath', '/data/autonomous-drifting/config/equilibrium_spec.json', @(s) ischar(s) || isstring(s));
addParameter(p, 'VehPath', '/data/autonomous-drifting/config/vehicle_params.json', @(s) ischar(s) || isstring(s));
addParameter(p, 'ExportPNG', true, @islogical);
parse(p, varargin{:});

style = ieee_plot_style();

% Load frozen equilibrium reference & actuator limits
eq = jsondecode(fileread(char(p.Results.EqSpecPath)));
dr = eq.nominal.drift;
beta_star_deg  = dr.beta_deg;
r_star         = dr.r_star;
delta_star_deg = dr.delta_deg;
Fx_star_kN     = dr.Fx_r_N / 1000.0;

vp = jsondecode(fileread(char(p.Results.VehPath)));
delta_max_deg = vp.actuators.delta_max_deg;
Fx_max_kN     = vp.actuators.Fx_r_max_cap_N / 1000.0;

% Load real timeseries CSVs for all 4 controllers
d4b_lqr  = readtable(fullfile(char(p.Results.LqrDir),  'LQR-5D_4B_outer_p3m_timeseries.csv'));
d4b_lmpc = readtable(fullfile(char(p.Results.LmpcDir), 'Linear-MPC_4B_outer_p3m_timeseries.csv'));
d4b_nmpc = readtable(fullfile(char(p.Results.NmpcDir), 'NMPC_4B_outer_p3m_timeseries.csv'));
d4b_rl   = readtable(fullfile(char(p.Results.RlDir),   'RL-DR-Hist_4B_outer_p3m_timeseries.csv'));

d5b_lqr  = readtable(fullfile(char(p.Results.LqrDir),  'LQR-5D_5B_B1_spin_aggravate_timeseries.csv'));
d5b_lmpc = readtable(fullfile(char(p.Results.LmpcDir), 'Linear-MPC_B1_spin_aggravate_timeseries.csv'));
d5b_nmpc = readtable(fullfile(char(p.Results.NmpcDir), 'NMPC_B1_spin_aggravate_timeseries.csv'));
d5b_rl   = readtable(fullfile(char(p.Results.RlDir),   'RL-DR-Hist_B1_spin_aggravate_timeseries.csv'));

datasets = { ...
    d4b_lqr, d4b_lmpc, d4b_nmpc, d4b_rl; ...
    d5b_lqr, d5b_lmpc, d5b_nmpc, d5b_rl};

ctrl_names  = {'LQR-5D', 'Linear MPC', 'NMPC', 'RL-DR-Hist'};
ctrl_colors = {style.colors.lqr, style.colors.linear_mpc, style.colors.nmpc, style.colors.rl};
ctrl_ls     = {'-', '--', '-.', '-'};
ctrl_lw     = [1.15, 1.30, 1.30, 1.35];

% -------------------------------------------------------------------------
% Create IEEE Double-Column Figure (7.16 in x 6.10 in)
% -------------------------------------------------------------------------
fig_width  = style.width_double;
fig_height = 6.10;
fig = figure('Visible', char(p.Results.Visible), 'Color', 'w', ...
    'Units', 'inches', 'Position', [1, 1, fig_width, fig_height], ...
    'PaperUnits', 'inches', 'PaperSize', [fig_width, fig_height], ...
    'PaperPosition', [0, 0, fig_width, fig_height]);

tlo = tiledlayout(fig, 5, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ylabels = {'\beta [deg]', 'r [rad/s]', 'e_r [m]', '\delta [deg]', 'F_{x,r} [kN]'};
refs    = [beta_star_deg, r_star, 0.0, delta_star_deg, Fx_star_kN];
col_titles = { ...
    '(a) Exp 4B: Radial Offset (e_{r,0} = +3.0 m)', ...
    '(b) Exp 5B: Mid-Run Spin Impulse (B1, t = 5.0 s)'};
xlims = {[0, 14], [4, 18]};

% Clean per-panel y-limits with generous headroom for actuator limits and peaks
ylims_mat = { ...
    [-14.5, -10.5], [-42.0,  6.0]; ...
    [0.42,   0.78], [-0.25,  1.45]; ...
    [-1.6,   3.4],  [-4.2,   6.3]; ...
    [-14.0, 15.0],  [-39.0, 39.0]; ...
    [-0.5,   9.3],  [-0.5,   9.3]};

h_leg = gobjects(0);
leg_labels = {};

for row = 1:5
    for col = 1:2
        tile_idx = (row - 1) * 2 + col;
        ax = nexttile(tlo, tile_idx);
        hold(ax, 'on');

        % Equilibrium reference line
        hr = yline(ax, refs(row), ':', 'Color', style.colors.reference, 'LineWidth', 1.0);
        if row == 1 && col == 1
            h_leg(end+1) = hr; %#ok<AGROW>
            leg_labels{end+1} = 'Equilibrium'; %#ok<AGROW>
        end

        % Mark impulse time on right column
        if col == 2
            xline(ax, 5.0, ':', 'Color', style.colors.warning, 'LineWidth', 0.9, ...
                'HandleVisibility', 'off');
        end

        % Mark actuator limits on rows 4 and 5
        if row == 4
            if col == 2
                yline(ax,  delta_max_deg, ':', 'Color', style.colors.warning, 'LineWidth', 0.85, ...
                    'HandleVisibility', 'off');
                yline(ax, -delta_max_deg, ':', 'Color', style.colors.warning, 'LineWidth', 0.85, ...
                    'HandleVisibility', 'off');
                text(ax, 17.7, delta_max_deg - 4.5, '\delta_{max} = +35^\circ', ...
                    'FontName', style.font_family, 'FontSize', 7.2, ...
                    'Color', style.colors.warning, 'HorizontalAlignment', 'right');
                text(ax, 17.7, -delta_max_deg + 5.0, '\delta_{min} = -35^\circ', ...
                    'FontName', style.font_family, 'FontSize', 7.2, ...
                    'Color', style.colors.warning, 'HorizontalAlignment', 'right');
            end
        elseif row == 5
            yline(ax, Fx_max_kN, ':', 'Color', style.colors.warning, 'LineWidth', 0.85, ...
                'HandleVisibility', 'off');
            yline(ax, 0.0, ':', 'Color', style.colors.warning, 'LineWidth', 0.85, ...
                'HandleVisibility', 'off');
            if col == 2
                text(ax, 17.7, Fx_max_kN - 1.15, 'F_{x,r,max} = 8.5 kN', ...
                    'FontName', style.font_family, 'FontSize', 7.2, ...
                    'Color', style.colors.warning, 'HorizontalAlignment', 'right');
            end
        end

        % Plot 4 controllers
        for ci = 1:4
            tbl = datasets{col, ci};
            y = extract_channel(tbl, row);
            hp = plot(ax, tbl.t_s, y, 'LineStyle', ctrl_ls{ci}, ...
                'Color', ctrl_colors{ci}, 'LineWidth', ctrl_lw(ci));
            if row == 1 && col == 1
                h_leg(end+1) = hp; %#ok<AGROW>
                leg_labels{end+1} = ctrl_names{ci}; %#ok<AGROW>
            end
        end

        % Mark impulse label cleanly in open whitespace on top-right panel
        if row == 1 && col == 2
            text(ax, 5.25, 2.2, 'Impulse (t=5 s)', 'FontName', style.font_family, ...
                'FontSize', 7.3, 'Color', style.colors.warning, 'FontWeight', 'bold', ...
                'BackgroundColor', [1 1 1 0.85], 'Margin', 1);
        end

        xlim(ax, xlims{col});
        ylim(ax, ylims_mat{row, col});

        if col == 1
            ylabel(ax, ylabels{row});
        end
        if row == 1
            title(ax, col_titles{col});
        end
        if row == 5
            xlabel(ax, 'Time t [s]');
        else
            set(ax, 'XTickLabel', []);
        end

        style.format_axes(ax);
    end
end

% Shared horizontal legend docked cleanly at the top (zero overlap with curves)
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

function y = extract_channel(tbl, row)
switch row
    case 1, y = tbl.beta_deg;
    case 2, y = tbl.r_rad_s;
    case 3, y = tbl.e_r_m;
    case 4, y = rad2deg(tbl.delta_applied_rad);
    case 5, y = tbl.Fx_r_applied_N / 1000.0;
end
end
