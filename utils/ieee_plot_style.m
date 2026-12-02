function s = ieee_plot_style(target, layout_type, custom_height)
%IEEE_PLOT_STYLE Standardized IEEE publication style specifications and formatting.
%
%   Syntax:
%     s = ieee_plot_style()
%     ieee_plot_style(fig)
%     ieee_plot_style(fig, 'single')
%     ieee_plot_style(fig, 'double')
%     ieee_plot_style(fig, 'single', custom_height_inches)
%     ieee_plot_style(ax)
%
%   Specifications:
%     - Single column width: 3.5 in (88.9 mm)
%     - Double column width: 7.16 in (181.9 mm)
%     - Font: Helvetica (clean sans-serif available on Linux headless MATLAB)
%     - Font sizes: Axis labels >= 8 pt (default 8.5 pt), legend >= 8 pt,
%       ticks >= 8 pt, titles 9.0 pt.
%     - Linewidths: Main curves 1.2 - 1.5 pt (default 1.3 pt), reference 1.2 pt,
%       grid 0.5 pt, axes 0.75 pt.
%     - Grid: Light gray dashed line [0.82 0.82 0.82], alpha 0.7.
%     - Fixed Okabe-Ito color palette:
%         reference:       #222222
%         LQR:             #0072B2
%         Linear MPC:      #E69F00
%         NMPC:            #009E73
%         RL:              #CC79A7
%         LQR-3D accent:   #56B4E9
%         warning/highl.:  #D55E00

% Dimensions (inches)
s.width_single = 3.5;
s.width_double = 7.16;
s.height_single_default = 2.625;
s.height_single_tall = 4.5;
s.height_double_default = 3.5;

% Typography
s.font_family = 'Helvetica';
s.font_size_label = 8.5;
s.font_size_tick = 8.0;
s.font_size_legend = 8.0;
s.font_size_title = 9.0;
s.font_size_annotation = 8.0;

% Linewidths (pt)
s.linewidth_main = 1.3;
s.linewidth_ref = 1.2;
s.linewidth_thin = 0.9;
s.linewidth_thick = 1.6;
s.linewidth_grid = 0.5;
s.linewidth_axis = 0.75;

% Grid
s.grid_color = [0.82, 0.82, 0.82];
s.grid_linestyle = '--';
s.grid_alpha = 0.7;

% Fixed Okabe-Ito Color Palette
c.reference   = hex2rgb('#222222');
c.lqr         = hex2rgb('#0072B2');
c.linear_mpc  = hex2rgb('#E69F00');
c.lmpc        = hex2rgb('#E69F00');
c.nmpc        = hex2rgb('#009E73');
c.rl          = hex2rgb('#CC79A7');
c.lqr_3d      = hex2rgb('#56B4E9');
c.warning     = hex2rgb('#D55E00');
c.highlight   = hex2rgb('#D55E00');

% Auxiliary neutrals and variant accents
c.black       = [0.0, 0.0, 0.0];
c.white       = [1.0, 1.0, 1.0];
c.gray        = [0.45, 0.45, 0.45];
c.light_gray  = [0.82, 0.82, 0.82];
c.yellow      = hex2rgb('#F0E442');
c.s1_baseline = [0.45, 0.45, 0.45];
c.opt_b_front = hex2rgb('#0072B2');
c.opt_b_rear  = hex2rgb('#D55E00');
s.colors = c;

% Function handles for object-oriented formatting
s.format_figure = @(fig, layout, h) format_figure_internal(fig, layout, h, s);
s.format_axes   = @(ax) format_axes_internal(ax, s);
s.format_legend = @(lgd) format_legend_internal(lgd, s);

% Apply formatting directly if target handle is provided
if nargin >= 1 && ~isempty(target) && ishghandle(target)
    target_type = get(target, 'Type');
    if strcmp(target_type, 'figure')
        layout = 'single';
        h_val = [];
        if nargin >= 2 && ~isempty(layout_type)
            layout = layout_type;
        end
        if nargin >= 3 && ~isempty(custom_height)
            h_val = custom_height;
        end
        format_figure_internal(target, layout, h_val, s);
    elseif strcmp(target_type, 'axes')
        format_axes_internal(target, s);
    end
end
end

function format_figure_internal(fig, layout, custom_height, s)
if strcmpi(layout, 'double')
    w = s.width_double;
    h = s.height_double_default;
else
    w = s.width_single;
    h = s.height_single_default;
end
if ~isempty(custom_height) && custom_height > 0
    h = custom_height;
end
set(fig, 'Units', 'inches', 'Position', [1, 1, w, h], ...
    'PaperUnits', 'inches', 'PaperSize', [w, h], ...
    'PaperPosition', [0, 0, w, h], 'Color', 'w');

all_ax = findall(fig, 'Type', 'axes');
for k = 1:numel(all_ax)
    format_axes_internal(all_ax(k), s);
end
all_lgd = findall(fig, 'Type', 'legend');
for k = 1:numel(all_lgd)
    format_legend_internal(all_lgd(k), s);
end
end

function format_axes_internal(ax, s)
set(ax, 'FontName', s.font_family, 'FontSize', s.font_size_tick, ...
    'LineWidth', s.linewidth_axis, 'Box', 'on', 'TickDir', 'out', ...
    'XColor', s.colors.reference, 'YColor', s.colors.reference, ...
    'GridColor', s.grid_color, 'GridAlpha', s.grid_alpha, ...
    'GridLineStyle', s.grid_linestyle);
grid(ax, 'on');

if isprop(ax, 'XLabel') && ~isempty(ax.XLabel)
    set(ax.XLabel, 'FontName', s.font_family, 'FontSize', s.font_size_label, ...
        'Color', s.colors.reference);
end
if isprop(ax, 'YLabel') && ~isempty(ax.YLabel)
    set(ax.YLabel, 'FontName', s.font_family, 'FontSize', s.font_size_label, ...
        'Color', s.colors.reference);
end
if isprop(ax, 'Title') && ~isempty(ax.Title)
    set(ax.Title, 'FontName', s.font_family, 'FontSize', s.font_size_title, ...
        'FontWeight', 'bold', 'Color', s.colors.reference);
end
end

function format_legend_internal(lgd, s)
set(lgd, 'FontName', s.font_family, 'FontSize', s.font_size_legend, ...
    'TextColor', s.colors.reference, 'Box', 'on', ...
    'EdgeColor', s.grid_color, 'Color', [1 1 1 0.92]);
end

function rgb = hex2rgb(hex_str)
if startsWith(hex_str, '#')
    hex_str = hex_str(2:end);
end
r = hex2dec(hex_str(1:2)) / 255;
g = hex2dec(hex_str(3:4)) / 255;
b = hex2dec(hex_str(5:6)) / 255;
rgb = [r, g, b];
end
