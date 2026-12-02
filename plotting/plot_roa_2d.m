function [fig, out_paths] = plot_roa_2d(controller_specs, varargin)
%PLOT_ROA_2D Reusable IEEE double-column 2D Region of Attraction (RoA) plotter.
%   Generates side-by-side 2D (d_beta0, d_r0) recovery heatmaps and an
%   overlaid RoA boundary contour panel using fixed Okabe-Ito colors.
%
%   Syntax:
%     [fig, out_paths] = plot_roa_2d(controller_specs)
%     [fig, out_paths] = plot_roa_2d(controller_specs, 'OutputPath', '...', ...)
%
%   Inputs:
%     controller_specs: Struct array or cell array of structs, each with:
%       .name      - Display name (e.g., 'LQR-5D', 'Linear MPC', 'NMPC', 'RL')
%       .color_key - Key in ieee_plot_style().colors (e.g., 'lqr', 'linear_mpc',
%                    'nmpc', 'rl') or 1x3 RGB vector
%       .data_path - Path to Exp 5A CSV or JSON file (optional if .grid_data given)
%       .grid_data - Optional inline struct with fields:
%                    d_beta0_deg, d_r0_rad_s, recovered, T_rec_s
%
%   Name-Value Parameters:
%     'OutputPath'  - Target PDF path (default: results/ieee_figures/fig5_roa_2d.pdf)
%     'Visible'     - 'off' (default) or 'on'
%     'ExportPNG'   - Logical, also export 300 DPI PNG (default: true)
%     'ShowOverlay' - Logical, include overlaid RoA contour panel (default: true)
%     'CLimMax'     - Max recovery time [s] for colorbar (default: 15.0)

p = inputParser;
addRequired(p, 'controller_specs');
addParameter(p, 'OutputPath', '/data/autonomous-drifting/results/ieee_figures/fig5_roa_2d.pdf', @(s) ischar(s) || isstring(s));
addParameter(p, 'Visible', 'off', @(s) ischar(s) || isstring(s));
addParameter(p, 'ExportPNG', true, @islogical);
addParameter(p, 'ShowOverlay', true, @islogical);
addParameter(p, 'CLimMax', 15.0, @(x) isnumeric(x) && isscalar(x) && x > 0);
parse(p, controller_specs, varargin{:});

if iscell(controller_specs)
    specs = [controller_specs{:}];
else
    specs = controller_specs;
end
n_ctrl = numel(specs);
assert(n_ctrl >= 1, 'plot_roa_2d:EmptyInput', 'At least one controller spec is required.');

style = ieee_plot_style();

% -------------------------------------------------------------------------
% 1. Load and structure 13x13 grid data for each controller
% -------------------------------------------------------------------------
grids = cell(1, n_ctrl);
colors = zeros(n_ctrl, 3);
line_styles = {'-', '--', '-.', ':'};

for i = 1:n_ctrl
    grids{i} = load_roa_grid(specs(i));
    colors(i, :) = resolve_color(specs(i), style);
end

% -------------------------------------------------------------------------
% 2. Configure IEEE Double-Column Layout (7.16 in width)
% -------------------------------------------------------------------------
n_panels = n_ctrl + double(p.Results.ShowOverlay);
if n_panels <= 3
    n_rows = 1;
    n_cols = n_panels;
    fig_height = 2.95;
else
    n_rows = 2;
    n_cols = ceil(n_panels / 2);
    fig_height = 4.95;
end

fig_width = style.width_double; % 7.16 in
fig = figure('Visible', char(p.Results.Visible), 'Color', 'w', ...
    'Units', 'inches', 'Position', [1, 1, fig_width, fig_height], ...
    'PaperUnits', 'inches', 'PaperSize', [fig_width, fig_height], ...
    'PaperPosition', [0, 0, fig_width, fig_height]);

tlo = tiledlayout(fig, n_rows, n_cols, 'TileSpacing', 'compact', 'Padding', 'compact');

% Clean sequential colormap for T_rec (dark blue -> teal -> warm yellow)
cmap = parula(256);

% -------------------------------------------------------------------------
% 3. Render individual controller RoA heatmaps
% -------------------------------------------------------------------------
for i = 1:n_ctrl
    ax = nexttile(tlo, i);
    g = grids{i};
    
    % Prepare masked T_rec matrix (NaN for failed/unrecovered points)
    T_plot = g.T_rec_mat;
    T_plot(~g.rec_mat) = NaN;
    
    % Plot heatmap with transparent NaNs over light-gray failure background
    set(ax, 'Color', [0.91, 0.91, 0.91]);
    hold(ax, 'on');
    
    im = imagesc(ax, g.beta_vec, g.r_vec, T_plot);
    set(im, 'AlphaData', double(g.rec_mat));
    set(ax, 'YDir', 'normal');
    colormap(ax, cmap);
    clim(ax, [0, p.Results.CLimMax]);
    
    % Overlay binary RoA recovery boundary contour
    if any(g.rec_mat(:)) && ~all(g.rec_mat(:))
        contour(ax, g.beta_vec, g.r_vec, double(g.rec_mat), [0.5, 0.5], ...
            'LineColor', colors(i, :), 'LineWidth', 1.6);
    end
    
    % Mark nominal equilibrium origin (0, 0)
    plot(ax, 0, 0, '+', 'Color', style.colors.reference, 'MarkerSize', 6, 'LineWidth', 1.1);
    
    % Compute & display RoA statistics
    n_succ = sum(g.rec_mat(:));
    n_tot = numel(g.rec_mat);
    pct = 100.0 * n_succ / n_tot;
    d_beta_step = abs(g.beta_vec(2) - g.beta_vec(1));
    d_r_step = abs(g.r_vec(2) - g.r_vec(1));
    area_val = n_succ * d_beta_step * d_r_step;
    
    panel_char = char('a' + i - 1);
    title(ax, sprintf('(%s) %s: %d/%d (%.1f%%)', panel_char, specs(i).name, n_succ, n_tot, pct), ...
        'Interpreter', 'none');
    
    % Subtle area badge in bottom-left
    text(ax, g.beta_vec(1) + 1.5, g.r_vec(1) + 0.14, ...
        sprintf('Area: %.0f deg\\cdotrad/s', area_val), ...
        'FontName', style.font_family, 'FontSize', 7.0, ...
        'BackgroundColor', [1 1 1 0.82], 'EdgeColor', [0.75 0.75 0.75], ...
        'Margin', 1.5, 'Color', style.colors.reference);
    
    xlim(ax, [g.beta_vec(1) - d_beta_step/2, g.beta_vec(end) + d_beta_step/2]);
    ylim(ax, [g.r_vec(1) - d_r_step/2, g.r_vec(end) + d_r_step/2]);
    xlabel(ax, '\Delta\beta_0 [deg]');
    ylabel(ax, '\Delta r_0 [rad/s]');
    style.format_axes(ax);
    
    % Attach colorbar on the last heatmap tile
    if i == n_ctrl
        cb = colorbar(ax);
        cb.Label.String = 'T_{rec} [s]';
        cb.Label.FontName = style.font_family;
        cb.Label.FontSize = style.font_size_label;
        cb.FontName = style.font_family;
        cb.FontSize = style.font_size_tick;
    end
end

% -------------------------------------------------------------------------
% 4. Render Overlaid RoA Boundary Comparison Panel
% -------------------------------------------------------------------------
if p.Results.ShowOverlay
    ax_ov = nexttile(tlo, n_ctrl + 1);
    hold(ax_ov, 'on');
    
    h_leg = gobjects(0);
    leg_names = {};
    for i = 1:n_ctrl
        g = grids{i};
        ls = line_styles{mod(i - 1, numel(line_styles)) + 1};
        if any(g.rec_mat(:))
            [~, hc] = contour(ax_ov, g.beta_vec, g.r_vec, double(g.rec_mat), [0.5, 0.5], ...
                'LineColor', colors(i, :), 'LineStyle', ls, 'LineWidth', 1.5);
            % Dummy line for clean legend entry (contour handles sometimes vary)
            hl = plot(ax_ov, NaN, NaN, 'Color', colors(i, :), 'LineStyle', ls, 'LineWidth', 1.5);
            h_leg(end+1) = hl; %#ok<AGROW>
            n_succ = sum(g.rec_mat(:));
            leg_names{end+1} = sprintf('%s (%d/%d)', specs(i).name, n_succ, numel(g.rec_mat)); %#ok<AGROW>
        end
    end
    
    plot(ax_ov, 0, 0, '+', 'Color', style.colors.reference, 'MarkerSize', 6, 'LineWidth', 1.1, ...
        'HandleVisibility', 'off');
    
    g1 = grids{1};
    d_b = abs(g1.beta_vec(2) - g1.beta_vec(1));
    d_r = abs(g1.r_vec(2) - g1.r_vec(1));
    xlim(ax_ov, [g1.beta_vec(1) - d_b/2, g1.beta_vec(end) + d_b/2]);
    ylim(ax_ov, [g1.r_vec(1) - d_r/2, g1.r_vec(end) + d_r/2]);
    xlabel(ax_ov, '\Delta\beta_0 [deg]');
    ylabel(ax_ov, '\Delta r_0 [rad/s]');
    
    panel_char = char('a' + n_ctrl);
    title(ax_ov, sprintf('(%s) RoA Boundary Overlay', panel_char));
    
    if ~isempty(h_leg)
        lgd = legend(ax_ov, h_leg, leg_names, 'Orientation', 'horizontal');
        lgd.Layout.Tile = 'south';
        style.format_legend(lgd);
        set(lgd, 'FontSize', 7.5, 'NumColumns', min(4, numel(h_leg)));
    end
    style.format_axes(ax_ov);
end

% -------------------------------------------------------------------------
% 5. Export Figure
% -------------------------------------------------------------------------
[pdf_out, png_out] = export_ieee_fig(fig, char(p.Results.OutputPath), ...
    'ExportPNG', p.Results.ExportPNG, ...
    'Resolution', 300, ...
    'ContentType', 'vector', ...
    'BackgroundColor', 'white');

out_paths.pdf = pdf_out;
out_paths.png = png_out;
end

% =========================================================================
% Helper: Load standardized Exp 5A CSV/JSON or inline grid_data
% =========================================================================
function g = load_roa_grid(spec)
if isfield(spec, 'grid_data') && ~isempty(spec.grid_data)
    raw = spec.grid_data;
    d_beta = raw.d_beta0_deg(:);
    d_r = raw.d_r0_rad_s(:);
    rec = logical(raw.recovered(:));
    trec = double(raw.T_rec_s(:));
elseif isfield(spec, 'data_path') && ~isempty(spec.data_path)
    fpath = char(spec.data_path);
    assert(exist(fpath, 'file') == 2, 'plot_roa_2d:FileNotFound', 'Missing RoA file: %s', fpath);
    [~, ~, ext] = fileparts(fpath);
    if strcmpi(ext, '.csv')
        tbl = readtable(fpath);
        d_beta = tbl.d_beta0_deg;
        d_r = tbl.d_r0_rad_s;
        if ismember('recovered', tbl.Properties.VariableNames)
            rec = logical(tbl.recovered);
        else
            rec = logical(tbl.survived);
        end
        if ismember('T_rec_s', tbl.Properties.VariableNames)
            trec = double(tbl.T_rec_s);
        else
            trec = ones(size(d_beta));
        end
    elseif strcmpi(ext, '.json')
        j = jsondecode(fileread(fpath));
        if isfield(j, 'points')
            pts = j.points;
        elseif isfield(j, 'cases')
            pts = j.cases;
        elseif isfield(j, 'results')
            pts = j.results;
        else
            pts = j;
        end
        d_beta = arrayfun(@(x) x.d_beta0_deg, pts);
        d_r = arrayfun(@(x) x.d_r0_rad_s, pts);
        rec = arrayfun(@(x) logical(x.recovered), pts);
        trec = arrayfun(@(x) extract_trec(x), pts);
    else
        error('plot_roa_2d:UnsupportedFormat', 'Unsupported extension: %s', ext);
    end
else
    error('plot_roa_2d:MissingData', 'Controller spec must provide data_path or grid_data.');
end

beta_vec = sort(unique(d_beta(:)))';
r_vec = sort(unique(d_r(:)))';
nb = numel(beta_vec);
nr = numel(r_vec);

rec_mat = false(nr, nb);
T_rec_mat = nan(nr, nb);

for k = 1:numel(d_beta)
    ib = find(abs(beta_vec - d_beta(k)) < 1e-9, 1);
    ir = find(abs(r_vec - d_r(k)) < 1e-9, 1);
    if ~isempty(ib) && ~isempty(ir)
        rec_mat(ir, ib) = rec(k);
        if rec(k) && isfinite(trec(k))
            T_rec_mat(ir, ib) = trec(k);
        end
    end
end

g.beta_vec = beta_vec;
g.r_vec = r_vec;
g.rec_mat = rec_mat;
g.T_rec_mat = T_rec_mat;
end

function val = extract_trec(x)
if isfield(x, 'T_rec_s') && ~isempty(x.T_rec_s) && isnumeric(x.T_rec_s)
    val = double(x.T_rec_s);
else
    val = NaN;
end
end

function rgb = resolve_color(spec, style)
if isfield(spec, 'color_key') && ~isempty(spec.color_key)
    ck = spec.color_key;
    if isnumeric(ck) && numel(ck) == 3
        rgb = reshape(double(ck), 1, 3);
        return;
    elseif ischar(ck) || isstring(ck)
        key = lower(char(ck));
        if isfield(style.colors, key)
            rgb = style.colors.(key);
            return;
        end
    end
end
% Fallback matching by controller name
nm = lower(char(spec.name));
if contains(nm, '3d')
    rgb = style.colors.lqr_3d;
elseif contains(nm, 'lqr')
    rgb = style.colors.lqr;
elseif contains(nm, 'lmpc') || contains(nm, 'linear')
    rgb = style.colors.linear_mpc;
elseif contains(nm, 'nmpc')
    rgb = style.colors.nmpc;
elseif contains(nm, 'rl')
    rgb = style.colors.rl;
else
    rgb = style.colors.reference;
end
end
