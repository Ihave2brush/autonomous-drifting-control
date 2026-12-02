function [fig, out_paths] = plot_fig1_tire(varargin)
%PLOT_FIG1_TIRE Render IEEE Fig. 1 tire characteristics for publication.
%   Two stacked subplots at IEEE single-column width (3.5 in):
%     (a) Pure lateral force: Official MF52 reference vs simplified Pacejka
%         (S1 4300 N baseline, Option B front 4367.2 N, rear 4216.6 N),
%         marking the +/-18.56 deg (+/-0.3239 rad) official domain boundary
%         and analytical extension.
%     (b) Rear axle combined-slip lateral force reduction via smooth friction
%         circle at multiple Fx utilization levels (0, 0.25, 0.50, 0.75, 0.90, 0.95).
%
%   Data Sources:
%     - Reads config/vehicle_params.json and results/p0_option_b_fit/
%     - Falls back to S1 tire_parameters and static physical Option B defaults
%       during early smoke testing if P0 fit is not yet generated.
%
%   Outputs:
%     - results/ieee_figures/fig1_tire.pdf (vector)
%     - results/ieee_figures/fig1_tire.png (300 DPI preview)

p = inputParser;
addParameter(p, 'Visible', 'off', @(s) ischar(s) || isstring(s));
addParameter(p, 'OutputPath', '/data/autonomous-drifting/results/ieee_figures/fig1_tire.pdf', @(s) ischar(s) || isstring(s));
addParameter(p, 'ConfigPath', '/data/autonomous-drifting/config/vehicle_params.json', @(s) ischar(s) || isstring(s));
addParameter(p, 'FitDir', '/data/autonomous-drifting/results/p0_option_b_fit', @(s) ischar(s) || isstring(s));
addParameter(p, 'ExportPNG', true, @islogical);
parse(p, varargin{:});

% Initialize IEEE publication style
style = ieee_plot_style();

% -------------------------------------------------------------------------
% 1. Load or synthesize tire and vehicle parameters
% -------------------------------------------------------------------------
config_path = char(p.Results.ConfigPath);
fit_dir = char(p.Results.FitDir);

% S1 4300 N baseline parameters
s1_ref_file = '/data/autonomous-drifting/results/exp01_tire/initial_fit.mat';
has_s1_ref = exist(s1_ref_file, 'file') == 2;
if has_s1_ref
    s1_data = load(s1_ref_file);
    p_s1.B = s1_data.c.B;
    p_s1.C = s1_data.c.C;
    p_s1.D = s1_data.c.D;
    p_s1.E = s1_data.c.E;
    p_s1.Fz = 4300.0;
    ref_alpha_deg_s1 = rad2deg(s1_data.reference.alpha);
    ref_Fy_s1 = s1_data.reference.Fy;
else
    p_s1.B = 14.398374;
    p_s1.C = 1.464007;
    p_s1.D = 4679.9875;
    p_s1.E = -1.627093;
    p_s1.Fz = 4300.0;
    ref_alpha_deg_s1 = [];
    ref_Fy_s1 = [];
end
p_s1.alpha_official_max_rad = 0.3239;
p_s1.alpha_official_max_deg = rad2deg(p_s1.alpha_official_max_rad); % 18.5581 deg

% Physical static loads for D-segment RWD sedan (m=1750 kg, lf=1.40, lr=1.45, L=2.85)
m_val = 1750.0;
g_val = 9.81;
lf_val = 1.400;
lr_val = 1.450;
L_val = 2.850;
Fz_f_axle = m_val * g_val * lr_val / L_val; % 8734.342 N
Fz_r_axle = m_val * g_val * lf_val / L_val; % 8433.158 N
Fz_fw = Fz_f_axle / 2.0; % 4367.171 N
Fz_rw = Fz_r_axle / 2.0; % 4216.579 N

p_f = struct('B', [], 'C', [], 'D', [], 'E', [], 'Fz', Fz_fw, 'mu_nom', []);
p_r = struct('B', [], 'C', [], 'D', [], 'E', [], 'Fz', Fz_rw, 'mu_nom', []);

% Check if Option B fit directory has dedicated MAT or JSON files
opt_b_mat = fullfile(fit_dir, 'option_b_fit_data.mat');
if ~exist(opt_b_mat, 'file')
    opt_b_mat = fullfile(fit_dir, 'option_b_fit.mat');
end

if exist(opt_b_mat, 'file') == 2
    try
        f_data = load(opt_b_mat);
        fprintf('[plot_fig1_tire] Loaded Option B fit data from %s\n', opt_b_mat);
        if isfield(f_data, 'coeff_f')
            p_f.B = f_data.coeff_f.B;
            p_f.C = f_data.coeff_f.C;
            p_f.D = f_data.coeff_f.D;
            p_f.E = f_data.coeff_f.E;
            p_f.Fz = Fz_fw;
            p_f.mu_nom = p_f.D / p_f.Fz;
        end
        if isfield(f_data, 'coeff_r')
            p_r.B = f_data.coeff_r.B;
            p_r.C = f_data.coeff_r.C;
            p_r.D = f_data.coeff_r.D;
            p_r.E = f_data.coeff_r.E;
            p_r.Fz = Fz_rw;
            p_r.mu_nom = p_r.D / p_r.Fz;
        end
        if isfield(f_data, 'ref_s1') && ~isempty(f_data.ref_s1)
            ref_alpha_deg_s1 = rad2deg(f_data.ref_s1.alpha);
            ref_Fy_s1 = f_data.ref_s1.Fy;
        end
    catch ME
        warning('plot_fig1_tire:FitLoadError', 'Failed reading %s: %s', opt_b_mat, ME.message);
    end
end

% Check if vehicle_params.json exists and load/override
has_config = exist(config_path, 'file') == 2;
if has_config
    try
        vjson = jsondecode(fileread(config_path));
        fprintf('[plot_fig1_tire] Loaded vehicle config from %s\n', config_path);
        tire_cfg = struct();
        if isfield(vjson, 'tire')
            tire_cfg = vjson.tire;
        elseif isfield(vjson, 'tires')
            tire_cfg = vjson.tires;
        end
        
        if isfield(tire_cfg, 'front')
            if isfield(tire_cfg.front, 'B'), p_f.B = tire_cfg.front.B; end
            if isfield(tire_cfg.front, 'C'), p_f.C = tire_cfg.front.C; end
            if isfield(tire_cfg.front, 'D_w'), p_f.D = tire_cfg.front.D_w; end
            if isfield(tire_cfg.front, 'E'), p_f.E = tire_cfg.front.E; end
            if isfield(tire_cfg.front, 'Fz_w'), p_f.Fz = tire_cfg.front.Fz_w; end
            if isfield(tire_cfg.front, 'mu_nom'), p_f.mu_nom = tire_cfg.front.mu_nom; end
        end
        if isfield(tire_cfg, 'rear')
            if isfield(tire_cfg.rear, 'B'), p_r.B = tire_cfg.rear.B; end
            if isfield(tire_cfg.rear, 'C'), p_r.C = tire_cfg.rear.C; end
            if isfield(tire_cfg.rear, 'D_w'), p_r.D = tire_cfg.rear.D_w; end
            if isfield(tire_cfg.rear, 'E'), p_r.E = tire_cfg.rear.E; end
            if isfield(tire_cfg.rear, 'Fz_w'), p_r.Fz = tire_cfg.rear.Fz_w; end
            if isfield(tire_cfg.rear, 'mu_nom'), p_r.mu_nom = tire_cfg.rear.mu_nom; end
        end
    catch ME
        warning('plot_fig1_tire:ConfigParseError', 'Failed parsing %s: %s', config_path, ME.message);
    end
end

% Set Option B defaults if still unpopulated
if isempty(p_f.B)
    mu_nom_f = p_s1.D / p_s1.Fz; % ~1.088369
    p_f.B = p_s1.B;
    p_f.C = p_s1.C;
    p_f.D = mu_nom_f * Fz_fw; % ~4753.0 N
    p_f.E = p_s1.E;
    p_f.Fz = Fz_fw;
    p_f.mu_nom = mu_nom_f;
    fprintf('[plot_fig1_tire] Fallback: using Option B front estimate (Fz=%.1f N)\n', Fz_fw);
end
if isempty(p_r.B)
    mu_nom_r = p_s1.D / p_s1.Fz; % ~1.088369
    p_r.B = p_s1.B;
    p_r.C = p_s1.C;
    p_r.D = mu_nom_r * Fz_rw; % ~4589.2 N
    p_r.E = p_s1.E;
    p_r.Fz = Fz_rw;
    p_r.mu_nom = mu_nom_r;
    fprintf('[plot_fig1_tire] Fallback: using Option B rear estimate (Fz=%.1f N)\n', Fz_rw);
end
if isempty(p_f.mu_nom), p_f.mu_nom = p_f.D / p_f.Fz; end
if isempty(p_r.mu_nom), p_r.mu_nom = p_r.D / p_r.Fz; end

% -------------------------------------------------------------------------
% 2. Generate curve data
% -------------------------------------------------------------------------
alpha_bnd_deg = p_s1.alpha_official_max_deg; % 18.5581 deg
alpha_max_plot_deg = 35.0;

% Grid of slip angles for analytical curves
alpha_plot_deg = linspace(-alpha_max_plot_deg, alpha_max_plot_deg, 701)';
alpha_plot_rad = deg2rad(alpha_plot_deg);

% Pure lateral forces (single wheel)
pacejka_eval = @(a, p) p.D .* sin(p.C .* atan(p.B .* a - p.E .* (p.B .* a - atan(p.B .* a))));

Fy_s1 = pacejka_eval(alpha_plot_rad, p_s1);
Fy_f  = pacejka_eval(alpha_plot_rad, p_f);
Fy_r  = pacejka_eval(alpha_plot_rad, p_r);

% Partition domain into official vs analytical extension (separate neg/pos to prevent chord line)
is_official = abs(alpha_plot_deg) <= alpha_bnd_deg;
is_ext_neg  = alpha_plot_deg <= -alpha_bnd_deg;
is_ext_pos  = alpha_plot_deg >=  alpha_bnd_deg;

% Convert forces to kN for clean IEEE y-axis labels (eliminates 10^4 overlap with title)
Fy_s1_kN = Fy_s1 / 1000.0;
Fy_f_kN  = Fy_f  / 1000.0;
Fy_r_kN  = Fy_r  / 1000.0;

% Combined-slip rear axle forces across utilization levels
util_levels = [0.0, 0.25, 0.50, 0.75, 0.90, 0.95];
mu_r = p_r.mu_nom;
Fz_r_total = 2.0 * p_r.Fz; % Total rear axle static load = 8433.158 N
mu_Fz_r = mu_r * Fz_r_total; % Total rear axle pure lateral peak = 2*D_rw

Fy_axle_pure = 2.0 * Fy_r; % Pure lateral rear axle curve
eps_F = 0.05 * mu_Fz_r;

Fy_comb_axle = zeros(numel(alpha_plot_rad), numel(util_levels));
for k = 1:numel(util_levels)
    Fx_k = util_levels(k) * mu_Fz_r;
    Fy_cap_k = sqrt(max(mu_Fz_r^2 - Fx_k^2, eps_F^2));
    cap_ratio_k = Fy_cap_k / mu_Fz_r;
    Fy_comb_axle(:, k) = cap_ratio_k * Fy_axle_pure;
end
Fy_comb_axle_kN = Fy_comb_axle / 1000.0;

% -------------------------------------------------------------------------
% 3. Create IEEE Single-Column Figure (3.5 in width x 4.65 in height)
% -------------------------------------------------------------------------
fig_width = style.width_single;   % 3.5 in
fig_height = 4.65;                % 4.65 in (two stacked subplots with labels)

fig = figure('Visible', char(p.Results.Visible), 'Color', 'w', ...
    'Units', 'inches', 'Position', [1, 1, fig_width, fig_height], ...
    'PaperUnits', 'inches', 'PaperSize', [fig_width, fig_height], ...
    'PaperPosition', [0, 0, fig_width, fig_height]);

tlo = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

% =========================================================================
% Subplot (a): Pure Lateral Characteristics & Domain Extension
% =========================================================================
ax1 = nexttile(tlo, 1);
hold(ax1, 'on');

% 1. Shade official MF52 domain region
patch(ax1, [-alpha_bnd_deg, alpha_bnd_deg, alpha_bnd_deg, -alpha_bnd_deg], ...
    [-6.2, -6.2, 6.2, 6.2], [0.94 0.95 0.97], 'EdgeColor', 'none', ...
    'HandleVisibility', 'off');

% 2. Vertical boundary lines for official MF52 domain
xline(ax1, -alpha_bnd_deg, ':', 'Color', [0.45 0.45 0.45], 'LineWidth', 0.9, ...
    'HandleVisibility', 'off');
xline(ax1, alpha_bnd_deg, ':', 'Color', [0.45 0.45 0.45], 'LineWidth', 0.9, ...
    'HandleVisibility', 'off');

% 3. Official raw MF52 reference data
if ~isempty(ref_alpha_deg_s1)
    step_s = max(1, round(numel(ref_alpha_deg_s1) / 48));
    plot(ax1, ref_alpha_deg_s1(1:step_s:end), ref_Fy_s1(1:step_s:end) / 1000.0, 'o', ...
        'Color', [0.35 0.35 0.35], 'MarkerSize', 2.6, 'MarkerFaceColor', [0.75 0.75 0.75], ...
        'LineWidth', 0.5, 'DisplayName', 'MF52 Raw (4.3 kN)');
end

% 4. Baseline S1 Pacejka (4300 N)
plot(ax1, alpha_plot_deg(is_official), Fy_s1_kN(is_official), '-', ...
    'Color', style.colors.reference, 'LineWidth', style.linewidth_ref, ...
    'DisplayName', sprintf('S1 (%.0f N)', p_s1.Fz));
plot(ax1, alpha_plot_deg(is_ext_neg), Fy_s1_kN(is_ext_neg), '--', ...
    'Color', style.colors.reference, 'LineWidth', style.linewidth_ref, ...
    'HandleVisibility', 'off');
plot(ax1, alpha_plot_deg(is_ext_pos), Fy_s1_kN(is_ext_pos), '--', ...
    'Color', style.colors.reference, 'LineWidth', style.linewidth_ref, ...
    'HandleVisibility', 'off');

% 5. Option B Front Wheel (Fz = 4367.2 N)
plot(ax1, alpha_plot_deg(is_official), Fy_f_kN(is_official), '-', ...
    'Color', style.colors.lqr, 'LineWidth', style.linewidth_main, ...
    'DisplayName', sprintf('Front (%.1f N)', p_f.Fz));
plot(ax1, alpha_plot_deg(is_ext_neg), Fy_f_kN(is_ext_neg), '--', ...
    'Color', style.colors.lqr, 'LineWidth', style.linewidth_main, ...
    'HandleVisibility', 'off');
plot(ax1, alpha_plot_deg(is_ext_pos), Fy_f_kN(is_ext_pos), '--', ...
    'Color', style.colors.lqr, 'LineWidth', style.linewidth_main, ...
    'HandleVisibility', 'off');

% 6. Option B Rear Wheel (Fz = 4216.6 N)
plot(ax1, alpha_plot_deg(is_official), Fy_r_kN(is_official), '-', ...
    'Color', style.colors.warning, 'LineWidth', style.linewidth_main, ...
    'DisplayName', sprintf('Rear (%.1f N)', p_r.Fz));
plot(ax1, alpha_plot_deg(is_ext_neg), Fy_r_kN(is_ext_neg), '--', ...
    'Color', style.colors.warning, 'LineWidth', style.linewidth_main, ...
    'HandleVisibility', 'off');
plot(ax1, alpha_plot_deg(is_ext_pos), Fy_r_kN(is_ext_pos), '--', ...
    'Color', style.colors.warning, 'LineWidth', style.linewidth_main, ...
    'HandleVisibility', 'off');

% Domain label annotations
text(ax1, 0, 5.45, 'Official MF52 Domain (|\alpha| \leq 18.56^{\circ})', 'FontName', style.font_family, ...
    'FontSize', 7.0, 'HorizontalAlignment', 'center', 'Color', [0.3 0.3 0.3], 'Interpreter', 'tex');
text(ax1, -26.8, 4.90, 'Extension', 'FontName', style.font_family, ...
    'FontSize', 6.8, 'HorizontalAlignment', 'center', 'Color', [0.45 0.45 0.45]);
text(ax1, 26.8, 4.90, 'Extension', 'FontName', style.font_family, ...
    'FontSize', 6.8, 'HorizontalAlignment', 'center', 'Color', [0.45 0.45 0.45]);

xlim(ax1, [-alpha_max_plot_deg, alpha_max_plot_deg]);
ylim(ax1, [-6.0, 6.0]);
xlabel(ax1, 'Slip angle \alpha [deg]');
ylabel(ax1, 'Lateral force F_y [kN]');
title(ax1, '(a) Single-Wheel Pure Lateral Characteristics');

lgd1 = legend(ax1, 'Location', 'southeast');
style.format_legend(lgd1);
set(lgd1, 'FontSize', 6.8, 'NumColumns', 1);
style.format_axes(ax1);

% =========================================================================
% Subplot (b): Rear Axle Combined-Slip Smooth Friction Circle
% =========================================================================
ax2 = nexttile(tlo, 2);
hold(ax2, 'on');

% Shaded official domain
patch(ax2, [-alpha_bnd_deg, alpha_bnd_deg, alpha_bnd_deg, -alpha_bnd_deg], ...
    [-11.0, -11.0, 11.0, 11.0], [0.94 0.95 0.97], 'EdgeColor', 'none', ...
    'HandleVisibility', 'off');

xline(ax2, -alpha_bnd_deg, ':', 'Color', [0.45 0.45 0.45], 'LineWidth', 0.9, ...
    'HandleVisibility', 'off');
xline(ax2, alpha_bnd_deg, ':', 'Color', [0.45 0.45 0.45], 'LineWidth', 0.9, ...
    'HandleVisibility', 'off');

% Color mapping across utilization levels
comb_colors = [
    style.colors.lqr;         % 0.00: Blue
    style.colors.lqr_3d;      % 0.25: Sky Blue
    style.colors.nmpc;        % 0.50: Bluish Green
    style.colors.linear_mpc;  % 0.75: Orange
    style.colors.rl;          % 0.90: Reddish Purple
    style.colors.warning      % 0.95: Vermilion
];

for k = 1:numel(util_levels)
    u_val = util_levels(k);
    c_k = comb_colors(k, :);
    lgd_str = sprintf('%.2f', u_val);
    
    % Official domain (solid)
    plot(ax2, alpha_plot_deg(is_official), Fy_comb_axle_kN(is_official, k), '-', ...
        'Color', c_k, 'LineWidth', style.linewidth_main, 'DisplayName', lgd_str);
    % Analytical extension (dashed, separate negative and positive branches)
    plot(ax2, alpha_plot_deg(is_ext_neg), Fy_comb_axle_kN(is_ext_neg, k), '--', ...
        'Color', c_k, 'LineWidth', style.linewidth_main, 'HandleVisibility', 'off');
    plot(ax2, alpha_plot_deg(is_ext_pos), Fy_comb_axle_kN(is_ext_pos, k), '--', ...
        'Color', c_k, 'LineWidth', style.linewidth_main, 'HandleVisibility', 'off');
end

xlim(ax2, [-alpha_max_plot_deg, alpha_max_plot_deg]);
ylim(ax2, [-10.5, 10.5]);
xlabel(ax2, 'Rear slip angle \alpha_r [deg]');
ylabel(ax2, 'Rear axle F_{y,r} [kN]');
title(ax2, '(b) Rear Axle Combined-Slip Smooth Friction Circle');

lgd2 = legend(ax2, 'Location', 'southeast');
title(lgd2, 'F_{x,r}/(\mu_r F_{z,r})');
style.format_legend(lgd2);
set(lgd2, 'FontSize', 6.8, 'NumColumns', 2);
style.format_axes(ax2);

% -------------------------------------------------------------------------
% 4. Export Figure (PDF + PNG)
% -------------------------------------------------------------------------
output_target = char(p.Results.OutputPath);
[pdf_out, png_out] = export_ieee_fig(fig, output_target, ...
    'ExportPNG', p.Results.ExportPNG, ...
    'Resolution', 300, ...
    'ContentType', 'vector', ...
    'BackgroundColor', 'white');

out_paths.pdf = pdf_out;
out_paths.png = png_out;

fprintf('[plot_fig1_tire] Successfully rendered Fig. 1:\n  PDF: %s\n  PNG: %s\n', ...
    pdf_out, png_out);
end
