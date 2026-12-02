function [fig, out_paths] = plot_fig5_all_roa(varargin)
%PLOT_FIG5_ALL_ROA Render IEEE Fig. 5: 4-Controller 2D RoA Heatmaps & Boundary Overlay.
%   Double-column IEEE figure (7.16 in width x 5.25 in height):
%     Left 2x2 sub-grid: 2D (d_beta0, d_r0) recovery heatmaps with shared T_rec colorbar
%       (a) LQR-5D       (27/169, 16.0%)
%       (b) Linear MPC   (59/169, 34.9%)
%       (c) NMPC        (146/169, 86.4%)
%       (d) RL-DR-Hist  (130/169, 76.9%)
%     Right column:
%       (e) Overlaid RoA recovery boundary contours (all 4 controllers)
%       (f) 169-point Exp 5A outcome breakdown (stacked horizontal bar)

p = inputParser;
addParameter(p, 'Visible', 'off', @(s) ischar(s) || isstring(s));
addParameter(p, 'OutputPath', '/data/autonomous-drifting/results/ieee_figures/fig5_all_roa.pdf', @(s) ischar(s) || isstring(s));
addParameter(p, 'LqrCsv',  '/data/autonomous-drifting/results/exp04_lqr/exp05a_roa_grid.csv', @(s) ischar(s) || isstring(s));
addParameter(p, 'LmpcCsv', '/data/autonomous-drifting/results/exp05_linear_mpc/exp05a_roa_grid.csv', @(s) ischar(s) || isstring(s));
addParameter(p, 'NmpcCsv', '/data/autonomous-drifting/results/exp06_nmpc/exp05a_roa_grid.csv', @(s) ischar(s) || isstring(s));
addParameter(p, 'RlCsv',   '/data/autonomous-drifting/results/exp07_rl/exp05a_roa_grid_RL-DR-Hist.csv', @(s) ischar(s) || isstring(s));
addParameter(p, 'CLimMax', 12.0, @(x) isnumeric(x) && isscalar(x) && x > 0);
addParameter(p, 'ExportPNG', true, @islogical);
parse(p, varargin{:});

style = ieee_plot_style();

specs(1) = struct('name', 'LQR-5D',     'short', 'LQR-5D',  'color', style.colors.lqr,        'ls', '-',  'lw', 1.5, 'path', char(p.Results.LqrCsv));
specs(2) = struct('name', 'Linear MPC', 'short', 'LMPC',    'color', style.colors.linear_mpc, 'ls', '--', 'lw', 1.6, 'path', char(p.Results.LmpcCsv));
specs(3) = struct('name', 'NMPC',       'short', 'NMPC',    'color', style.colors.nmpc,       'ls', '-.', 'lw', 1.6, 'path', char(p.Results.NmpcCsv));
specs(4) = struct('name', 'RL-DR-Hist', 'short', 'RL-DR-H', 'color', style.colors.rl,         'ls', '-',  'lw', 1.7, 'path', char(p.Results.RlCsv));

n_ctrl = numel(specs);
grids = cell(1, n_ctrl);
counts = zeros(n_ctrl, 5); % [Recovered, Unsettled, beta_exceeded, e_r_exceeded, vx_too_low]

for i = 1:n_ctrl
    grids{i} = load_roa_csv(specs(i).path);
    counts(i, :) = grids{i}.breakdown;
end

% -------------------------------------------------------------------------
% Create IEEE Double-Column Figure (7.16 in x 5.25 in)
% -------------------------------------------------------------------------
fig_width  = style.width_double;
fig_height = 5.25;
fig = figure('Visible', char(p.Results.Visible), 'Color', 'w', ...
    'Units', 'inches', 'Position', [1, 1, fig_width, fig_height], ...
    'PaperUnits', 'inches', 'PaperSize', [fig_width, fig_height], ...
    'PaperPosition', [0, 0, fig_width, fig_height]);

outer = tiledlayout(fig, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

% Left 2x2 sub-layout for the 4 heatmaps + single shared horizontal colorbar
tlo_heat = tiledlayout(outer, 2, 2, 'TileSpacing', 'compact', 'Padding', 'none');
tlo_heat.Layout.Tile = 1;
tlo_heat.Layout.TileSpan = [1, 2];

cmap = parula(256);

for i = 1:n_ctrl
    ax = nexttile(tlo_heat, i);
    g = grids{i};

    T_plot = g.T_rec_mat;
    T_plot(~g.rec_mat) = NaN;

    set(ax, 'Color', [0.91, 0.91, 0.91]);
    hold(ax, 'on');

    im = imagesc(ax, g.beta_vec, g.r_vec, T_plot);
    set(im, 'AlphaData', double(g.rec_mat));
    set(ax, 'YDir', 'normal');
    colormap(ax, cmap);
    clim(ax, [0, p.Results.CLimMax]);

    if any(g.rec_mat(:)) && ~all(g.rec_mat(:))
        contour(ax, g.beta_vec, g.r_vec, double(g.rec_mat), [0.5, 0.5], ...
            'LineColor', specs(i).color, 'LineWidth', 1.5);
    end

    % Overlay hollow white-filled dots on recovered nodes that visited rear-tire
    % slip extrapolation |alpha_r| > 18.56 deg (#14 transparency)
    [ir_ex, ib_ex] = find(g.rec_mat & g.extrap_mat);
    if ~isempty(ir_ex)
        plot(ax, g.beta_vec(ib_ex), g.r_vec(ir_ex), 'o', ...
            'MarkerSize', 2.6, 'MarkerEdgeColor', [0.10, 0.10, 0.10], ...
            'MarkerFaceColor', [1.0, 1.0, 1.0], 'LineWidth', 0.55);
    end

    % Equilibrium origin marker
    plot(ax, 0, 0, '+', 'Color', style.colors.reference, 'MarkerSize', 6, 'LineWidth', 1.1);

    n_succ = sum(g.rec_mat(:));
    n_indom = sum(g.rec_mat(:) & ~g.extrap_mat(:));
    n_tot  = numel(g.rec_mat);
    pct    = 100.0 * n_succ / n_tot;

    panel_char = char('a' + i - 1);
    title(ax, sprintf('(%s) %s: %d/169 (%d in-dom.)', panel_char, specs(i).short, n_succ, n_indom), ...
        'Interpreter', 'none');

    d_b = abs(g.beta_vec(2) - g.beta_vec(1));
    d_r = abs(g.r_vec(2) - g.r_vec(1));
    xlim(ax, [g.beta_vec(1) - d_b/2, g.beta_vec(end) + d_b/2]);
    ylim(ax, [g.r_vec(1) - d_r/2, g.r_vec(end) + d_r/2]);
    xticks(ax, [-30, -15, 0, 15, 30]);
    yticks(ax, [-1.2, -0.6, 0, 0.6, 1.2]);

    if i == 3 || i == 4
        xlabel(ax, '\Delta\beta_0 [deg]');
    else
        set(ax, 'XTickLabel', []);
    end
    if i == 1 || i == 3
        ylabel(ax, '\Delta r_0 [rad/s]');
    else
        set(ax, 'YTickLabel', []);
    end
    style.format_axes(ax);
    set(ax, 'FontSize', 8.0);
    set(ax.Title, 'FontSize', 7.8);
end

% Shared horizontal colorbar attached cleanly to the 2x2 heatmap sub-layout
cb = colorbar(ax, 'horizontal');
cb.Layout.Tile = 'south';
cb.Label.String = 'Terminal Settling Time T_{rec} [s] (gray = unrec.; white dot = |\alpha_r|>18.56^\circ)';
cb.Label.FontName = style.font_family;
cb.Label.FontSize = 7.6;
cb.FontName = style.font_family;
cb.FontSize = 8.0;

% Right 2x1 sub-layout: (e) RoA Boundary Overlay + (f) Outcome Breakdown
tlo_right = tiledlayout(outer, 2, 1, 'TileSpacing', 'compact', 'Padding', 'none');
tlo_right.Layout.Tile = 3;
tlo_right.Layout.TileSpan = [1, 1];

% Panel (e): Overlaid RoA Boundaries
ax_ov = nexttile(tlo_right, 1);
hold(ax_ov, 'on');
h_leg = gobjects(1, n_ctrl);
leg_names = cell(1, n_ctrl);
for i = 1:n_ctrl
    g = grids{i};
    contour(ax_ov, g.beta_vec, g.r_vec, double(g.rec_mat), [0.5, 0.5], ...
        'LineColor', specs(i).color, 'LineStyle', specs(i).ls, 'LineWidth', specs(i).lw);
    h_leg(i) = plot(ax_ov, NaN, NaN, 'Color', specs(i).color, ...
        'LineStyle', specs(i).ls, 'LineWidth', specs(i).lw);
    leg_names{i} = sprintf('%s (%d)', specs(i).short, sum(g.rec_mat(:)));
end
plot(ax_ov, 0, 0, '+', 'Color', style.colors.reference, 'MarkerSize', 6, 'LineWidth', 1.1, ...
    'HandleVisibility', 'off');

g1 = grids{1};
d_b = abs(g1.beta_vec(2) - g1.beta_vec(1));
d_r = abs(g1.r_vec(2) - g1.r_vec(1));
xlim(ax_ov, [g1.beta_vec(1) - d_b/2, g1.beta_vec(end) + d_b/2]);
ylim(ax_ov, [g1.r_vec(1) - d_r/2, g1.r_vec(end) + d_r/2]);
xticks(ax_ov, [-30, -15, 0, 15, 30]);
yticks(ax_ov, [-1.2, -0.6, 0, 0.6, 1.2]);
xlabel(ax_ov, '\Delta\beta_0 [deg]');
ylabel(ax_ov, '\Delta r_0 [rad/s]');
title(ax_ov, '(e) 2D Recovery Boundary Overlay');
style.format_axes(ax_ov);
set(ax_ov, 'FontSize', 8.0);
set(ax_ov.Title, 'FontSize', 8.5);

lgd_ov = legend(ax_ov, h_leg, leg_names, 'Location', 'southoutside', 'NumColumns', 2);
style.format_legend(lgd_ov);
set(lgd_ov, 'FontSize', 7.4);

% Panel (f): 169-Point Outcome Breakdown Stacked Horizontal Bar
ax_bar = nexttile(tlo_right, 2);
hold(ax_bar, 'on');

% Order top-to-bottom: LQR-5D, LMPC, RL-Hist, NMPC (or LQR -> LMPC -> NMPC -> RL-Hist)
y_pos = 1:n_ctrl;
bh = barh(ax_bar, y_pos, counts, 0.58, 'stacked', 'EdgeColor', 'none');

bar_colors = [ ...
    0.00, 0.62, 0.45; ... % Recovered (#009E73)
    0.88, 0.82, 0.40; ... % Survived unsettled
    0.84, 0.37, 0.00; ... % |beta| > 70 deg (#D55E00)
    0.34, 0.71, 0.91; ... % |e_r| > 6 m (#56B4E9)
    0.45, 0.45, 0.45];    % v_x < 2 m/s
bar_labels = {'Rec.', 'Unset.', '|\beta|', '|e_r|', 'v_x'};

for k = 1:5
    bh(k).FaceColor = bar_colors(k, :);
end

% Add exact recovered count label on right of recovered bar or inside
for i = 1:n_ctrl
    n_rec = counts(i, 1);
    if n_rec >= 50
        text(ax_bar, n_rec / 2, y_pos(i), sprintf('%d', n_rec), ...
            'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
            'Color', 'w', 'FontName', style.font_family, 'FontSize', 7.8, 'FontWeight', 'bold');
    else
        text(ax_bar, n_rec + 3, y_pos(i), sprintf('%d', n_rec), ...
            'HorizontalAlignment', 'left', 'VerticalAlignment', 'middle', ...
            'Color', style.colors.reference, 'FontName', style.font_family, 'FontSize', 7.6, 'FontWeight', 'bold');
    end
end

set(ax_bar, 'YDir', 'reverse');
yticks(ax_bar, y_pos);
yticklabels(ax_bar, {specs.short});
xlim(ax_bar, [0, 169]);
xticks(ax_bar, [0, 42, 85, 127, 169]);
xlabel(ax_bar, 'Grid Points (N = 169)');
title(ax_bar, '(f) Exp 5A Outcome Breakdown');
style.format_axes(ax_bar);
set(ax_bar, 'FontSize', 8.0);
set(ax_bar.Title, 'FontSize', 8.5);
grid(ax_bar, 'on');
ax_bar.YGrid = 'off';

lgd_bar = legend(ax_bar, bh, bar_labels, 'Location', 'southoutside', 'NumColumns', 3);
style.format_legend(lgd_bar);
set(lgd_bar, 'FontSize', 7.2);

[pdf_out, png_out] = export_ieee_fig(fig, char(p.Results.OutputPath), ...
    'ExportPNG', p.Results.ExportPNG, 'Resolution', 300, ...
    'ContentType', 'vector', 'BackgroundColor', 'white');
out_paths.pdf = pdf_out;
out_paths.png = png_out;
end

function g = load_roa_csv(fpath)
assert(exist(fpath, 'file') == 2, 'plot_fig5_all_roa:FileNotFound', 'Missing RoA CSV: %s', fpath);
tbl = readtable(fpath);

d_beta = double(tbl.d_beta0_deg);
d_r    = double(tbl.d_r0_rad_s);
rec    = logical(tbl.recovered);
trec   = double(tbl.T_rec_s);
reasons = string(tbl.termination_reason);
if ismember('alpha_r_extrap_ratio', tbl.Properties.VariableNames)
    extrap = double(tbl.alpha_r_extrap_ratio) > 1e-12;
else
    extrap = false(size(rec));
end

beta_vec = sort(unique(d_beta(:)))';
r_vec    = sort(unique(d_r(:)))';
nb = numel(beta_vec);
nr = numel(r_vec);

rec_mat    = false(nr, nb);
extrap_mat = false(nr, nb);
T_rec_mat  = nan(nr, nb);

for k = 1:numel(d_beta)
    ib = find(abs(beta_vec - d_beta(k)) < 1e-9, 1);
    ir = find(abs(r_vec - d_r(k)) < 1e-9, 1);
    if ~isempty(ib) && ~isempty(ir)
        rec_mat(ir, ib) = rec(k);
        extrap_mat(ir, ib) = extrap(k);
        if rec(k) && isfinite(trec(k))
            T_rec_mat(ir, ib) = trec(k);
        end
    end
end

n_rec   = sum(rec);
n_unset = sum(~rec & reasons == "none");
n_beta  = sum(reasons == "beta_exceeded");
n_er    = sum(reasons == "e_r_exceeded");
n_vx    = sum(reasons == "vx_too_low");

g.beta_vec   = beta_vec;
g.r_vec      = r_vec;
g.rec_mat    = rec_mat;
g.extrap_mat = extrap_mat;
g.T_rec_mat  = T_rec_mat;
g.breakdown  = [n_rec, n_unset, n_beta, n_er, n_vx];
end
