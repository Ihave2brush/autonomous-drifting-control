function [fig, out_paths] = plot_fig2_equilibrium(varargin)
%PLOT_FIG2_EQUILIBRIUM Render IEEE Fig. 2: Skidpad 5D Geometry & Drift Equilibria.
%   Double-column IEEE figure (7.16 in width):
%     (a) Rotation-invariant 5D polar error geometry schematic on Skidpad
%         showing R*, rho, theta, e_r, chi_tan, e_chi, beta, psi, delta, vx, vy.
%     (b) Steady-state drift equilibrium existence curves across (V, R, mu)
%         and 3D open-loop eigenvalues lambda(A_3) highlighting saddle instability.
%
%   Data Sources:
%     - Reads config/equilibrium_spec.json and results/exp03_equilibrium/
%       when available.
%     - Falls back to clearly labeled placeholder curves during pre-Exp3
%       smoke testing.

p = inputParser;
addParameter(p, 'Visible', 'off', @(s) ischar(s) || isstring(s));
addParameter(p, 'OutputPath', '/data/autonomous-drifting/results/ieee_figures/fig2_equilibrium.pdf', @(s) ischar(s) || isstring(s));
addParameter(p, 'SpecPath', '/data/autonomous-drifting/config/equilibrium_spec.json', @(s) ischar(s) || isstring(s));
addParameter(p, 'Exp03Dir', '/data/autonomous-drifting/results/exp03_equilibrium', @(s) ischar(s) || isstring(s));
addParameter(p, 'ExportPNG', true, @islogical);
parse(p, varargin{:});

style = ieee_plot_style();

% -------------------------------------------------------------------------
% 1. Load Exp 3 equilibrium data if available
% -------------------------------------------------------------------------
[eq_data, is_real_data] = load_exp03_data(char(p.Results.SpecPath), char(p.Results.Exp03Dir));

% -------------------------------------------------------------------------
% 2. Create IEEE Double-Column Figure (7.16 in x 3.45 in)
% -------------------------------------------------------------------------
fig_width = style.width_double; % 7.16 in
fig_height = 3.45;

fig = figure('Visible', char(p.Results.Visible), 'Color', 'w', ...
    'Units', 'inches', 'Position', [1, 1, fig_width, fig_height], ...
    'PaperUnits', 'inches', 'PaperSize', [fig_width, fig_height], ...
    'PaperPosition', [0, 0, fig_width, fig_height]);

% Outer 1x2 layout: Left = (a) Geometry schematic, Right = (b) nested 2x1 curves
tlo_main = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% =========================================================================
% Panel (a): Skidpad 5D Polar Error Geometry Schematic
% =========================================================================
ax_geo = nexttile(tlo_main, 1);
draw_skidpad_geometry(ax_geo, style);

% =========================================================================
% Panel (b): Equilibrium Existence Curves (top) & Eigenvalues (bottom)
% =========================================================================
tlo_right = tiledlayout(tlo_main, 2, 1, 'TileSpacing', 'compact', 'Padding', 'none');
tlo_right.Layout.Tile = 2;

% --- (b1) Top-right: Drift equilibrium beta* & delta* vs V ---
ax_b1 = nexttile(tlo_right, 1);
hold(ax_b1, 'on');

plot(ax_b1, eq_data.V_vec, eq_data.beta_drift_deg, '-o', ...
    'Color', style.colors.lqr, 'LineWidth', style.linewidth_main, ...
    'MarkerSize', 3.5, 'DisplayName', '\beta^* (drift)');
plot(ax_b1, eq_data.V_vec, eq_data.delta_drift_deg, '-s', ...
    'Color', style.colors.warning, 'LineWidth', style.linewidth_main, ...
    'MarkerSize', 3.5, 'DisplayName', '\delta^* (countersteer)');
plot(ax_b1, eq_data.V_vec, eq_data.beta_norm_deg, '--', ...
    'Color', style.colors.gray, 'LineWidth', 1.0, ...
    'DisplayName', '\beta^* (normal)');

% Nominal operating point (V_nom from eq_data, e.g. 15.0 m/s, R* = 25 m)
v_nom = 15.0;
if isfield(eq_data, 'V_nom') && ~isempty(eq_data.V_nom)
    v_nom = eq_data.V_nom;
end
xline(ax_b1, v_nom, ':', 'Color', style.colors.reference, 'LineWidth', 0.9, 'HandleVisibility', 'off');
if isfield(eq_data, 'nom_beta_deg')
    plot(ax_b1, v_nom, eq_data.nom_beta_deg, 'p', 'Color', style.colors.reference, ...
        'MarkerFaceColor', style.colors.linear_mpc, 'MarkerSize', 7, 'HandleVisibility', 'off');
end

ylabel(ax_b1, 'Angle [deg]');
xlabel(ax_b1, 'Speed V [m/s] (R^* = 25 m, \mu_{nom})');
if is_real_data
    title(ax_b1, '(b) Drift Equilibrium Branches (V Sweep)');
else
    title(ax_b1, '(b) Drift Equilibrium Branches [SMOKE PLACEHOLDER]');
end
lgd_b1 = legend(ax_b1, 'Location', 'southwest');
style.format_legend(lgd_b1);
set(lgd_b1, 'FontSize', 7.0, 'NumColumns', 2);
style.format_axes(ax_b1);

% --- (b2) Bottom-right: 3D Open-loop eigenvalues lambda(A_3) ---
ax_b2 = nexttile(tlo_right, 2);
hold(ax_b2, 'on');

% Shade unstable right-half plane Re(lambda) > 0
x_max_eig = max([2.5; real(eq_data.eig_drift(:)) + 0.5; real(eq_data.eig_nom_drift(:)) + 0.5]);
x_min_eig = min([-14.0; real(eq_data.eig_norm(:)) - 0.5; real(eq_data.eig_drift(:)) - 0.8; real(eq_data.eig_nom_drift(:)) - 0.8]);
patch(ax_b2, [0, x_max_eig, x_max_eig, 0], [-10, -10, 10, 10], ...
    [1.0, 0.93, 0.92], 'EdgeColor', 'none', 'HandleVisibility', 'off');
xline(ax_b2, 0, '--', 'Color', style.colors.reference, 'LineWidth', 1.0, 'HandleVisibility', 'off');

% Plot normal cornering eigenvalues (stable)
plot(ax_b2, real(eq_data.eig_norm), imag(eq_data.eig_norm), 's', ...
    'Color', style.colors.nmpc, 'MarkerFaceColor', style.colors.nmpc, ...
    'MarkerSize', 4.5, 'DisplayName', 'Normal (stable)');

% Plot drift equilibrium eigenvalues across V/R/mu sweep
plot(ax_b2, real(eq_data.eig_drift), imag(eq_data.eig_drift), 'o', ...
    'Color', style.colors.lqr, 'MarkerSize', 4.0, 'DisplayName', 'Drift sweep');

% Highlight nominal drift eigenvalues
if isfield(eq_data, 'eig_nom_drift') && ~isempty(eq_data.eig_nom_drift)
    plot(ax_b2, real(eq_data.eig_nom_drift), imag(eq_data.eig_nom_drift), 'p', ...
        'Color', style.colors.reference, 'MarkerFaceColor', style.colors.warning, ...
        'MarkerSize', 8, 'DisplayName', 'Nominal drift');
end

ylim_abs = max([3.5; abs(imag(eq_data.eig_drift(:))) + 0.5; abs(imag(eq_data.eig_norm(:))) + 0.5]);
xlim(ax_b2, [x_min_eig, x_max_eig]);
ylim(ax_b2, [-ylim_abs, ylim_abs]);
xlabel(ax_b2, 'Re(\lambda) [s^{-1}]');
ylabel(ax_b2, 'Im(\lambda) [s^{-1}]');
title(ax_b2, '(c) 3D Open-Loop Eigenvalues \lambda(A_3)');
text(ax_b2, 0.15, ylim_abs*0.80, 'Unstable', 'FontName', style.font_family, ...
    'FontSize', 7.0, 'Color', style.colors.warning, 'FontWeight', 'bold');

lgd_b2 = legend(ax_b2, 'Location', 'northwest');
style.format_legend(lgd_b2);
set(lgd_b2, 'FontSize', 7.0);
style.format_axes(ax_b2);

% -------------------------------------------------------------------------
% 3. Export Figure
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
% Helper: Vector Schematic of Skidpad 5D Polar Error Geometry
% =========================================================================
function draw_skidpad_geometry(ax, style)
hold(ax, 'on');

% Target circle arc (centered at O = (0,0), radius R* = 5.0 schematic units)
R_vis = 5.0;
ang_arc = linspace(0.05, 1.35, 120);
plot(ax, R_vis * cos(ang_arc), R_vis * sin(ang_arc), '--', ...
    'Color', style.colors.reference, 'LineWidth', 1.2);
text(ax, R_vis*cos(1.18) - 0.35, R_vis*sin(1.18) + 0.25, 'R^*', ...
    'FontName', style.font_family, 'FontSize', 8.5, 'FontWeight', 'bold', 'Color', style.colors.reference);

% World axes at Origin O
plot(ax, [0, 1.6], [0, 0], '-', 'Color', [0.55 0.55 0.55], 'LineWidth', 0.8);
plot(ax, [0, 0], [0, 1.6], '-', 'Color', [0.55 0.55 0.55], 'LineWidth', 0.8);
text(ax, 1.7, 0, 'X', 'FontName', style.font_family, 'FontSize', 7.5, 'Color', [0.4 0.4 0.4]);
text(ax, 0, 1.75, 'Y', 'FontName', style.font_family, 'FontSize', 7.5, 'Color', [0.4 0.4 0.4]);
plot(ax, 0, 0, 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 3.5);
text(ax, -0.35, -0.35, 'O', 'FontName', style.font_family, 'FontSize', 8.0);

% Vehicle CG at polar (rho, theta) with positive radial error e_r > 0
theta = deg2rad(42);
e_r_vis = 1.45;
rho = R_vis + e_r_vis;
cg_x = rho * cos(theta);
cg_y = rho * sin(theta);

% Radial ray O -> CG
plot(ax, [0, cg_x], [0, cg_y], '-', 'Color', style.colors.lqr, 'LineWidth', 1.0);
% Highlight e_r segment beyond R*
plot(ax, [R_vis*cos(theta), cg_x], [R_vis*sin(theta), cg_y], '-', ...
    'Color', style.colors.warning, 'LineWidth', 2.0);
text(ax, (R_vis + 0.55*e_r_vis)*cos(theta) + 0.2, (R_vis + 0.55*e_r_vis)*sin(theta) - 0.35, ...
    'e_r = \rho - R^*', 'FontName', style.font_family, 'FontSize', 7.8, ...
    'Color', style.colors.warning, 'FontWeight', 'bold');
text(ax, 0.42*R_vis*cos(theta) - 0.45, 0.42*R_vis*sin(theta) + 0.25, ...
    '\rho', 'FontName', style.font_family, 'FontSize', 8.5, 'Color', style.colors.lqr);

% Theta arc
th_arc = linspace(0, theta, 30);
plot(ax, 1.3*cos(th_arc), 1.3*sin(th_arc), '-', 'Color', [0.4 0.4 0.4], 'LineWidth', 0.8);
text(ax, 1.55*cos(theta/2), 1.55*sin(theta/2), '\theta', 'FontName', style.font_family, 'FontSize', 8.0);

% CCW tangent direction chi_tan = theta + pi/2 at CG
chi_tan = theta + pi/2;
quiver(ax, cg_x, cg_y, 2.25*cos(chi_tan), 2.25*sin(chi_tan), 0, ...
    'Color', style.colors.reference, 'LineStyle', '--', 'LineWidth', 1.0, 'MaxHeadSize', 0.35);
text(ax, cg_x + 2.35*cos(chi_tan) - 0.20, cg_y + 2.35*sin(chi_tan) + 0.28, ...
    '\chi_{tan} = \theta + \pi/2', 'FontName', style.font_family, 'FontSize', 7.5, ...
    'Color', style.colors.reference);

% Vehicle heading psi (CCW drift: nose points inward, psi > chi_tan)
e_chi = deg2rad(10);      % course error relative to tangent
beta  = deg2rad(-24);     % negative sideslip in CCW drift
chi   = chi_tan + e_chi;  % velocity vector course angle
psi   = chi - beta;       % heading angle

% Draw car body box at (cg_x, cg_y) rotated by psi
L_car = 1.65; W_car = 0.78;
corners = [-L_car/2, -W_car/2; L_car/2, -W_car/2; L_car/2, W_car/2; -L_car/2, W_car/2; -L_car/2, -W_car/2]';
R_psi = [cos(psi), -sin(psi); sin(psi), cos(psi)];
c_rot = R_psi * corners + [cg_x; cg_y];
patch(ax, c_rot(1, 1:4), c_rot(2, 1:4), [0.88 0.93 0.98], ...
    'EdgeColor', style.colors.lqr, 'LineWidth', 1.2, 'FaceAlpha', 0.85);

% Draw front steered wheels (countersteer delta < 0: pointing toward outside/right)
delta_vis = deg2rad(-22);
draw_wheel(ax, cg_x, cg_y, psi, L_car*0.35,  W_car*0.48, delta_vis, style.colors.reference);
draw_wheel(ax, cg_x, cg_y, psi, L_car*0.35, -W_car*0.48, delta_vis, style.colors.reference);
draw_wheel(ax, cg_x, cg_y, psi, -L_car*0.35,  W_car*0.48, 0, style.colors.reference);
draw_wheel(ax, cg_x, cg_y, psi, -L_car*0.35, -W_car*0.48, 0, style.colors.reference);

% Body heading axis x_b and velocity vector V
quiver(ax, cg_x, cg_y, 1.85*cos(psi), 1.85*sin(psi), 0, ...
    'Color', style.colors.lqr, 'LineWidth', 1.2, 'MaxHeadSize', 0.35);
text(ax, cg_x + 1.95*cos(psi) - 0.1, cg_y + 1.95*sin(psi) + 0.15, ...
    'x_b (\psi)', 'FontName', style.font_family, 'FontSize', 7.5, 'Color', style.colors.lqr);

% Body lateral axis y_b (v_y)
quiver(ax, cg_x, cg_y, 0.95*cos(psi + pi/2), 0.95*sin(psi + pi/2), 0, ...
    'Color', style.colors.lqr_3d, 'LineWidth', 1.0, 'MaxHeadSize', 0.4);
text(ax, cg_x + 1.05*cos(psi + pi/2) - 0.45, cg_y + 1.05*sin(psi + pi/2), ...
    'y_b', 'FontName', style.font_family, 'FontSize', 7.2, 'Color', style.colors.lqr_3d);

% Velocity vector V (course angle chi)
quiver(ax, cg_x, cg_y, 2.0*cos(chi), 2.0*sin(chi), 0, ...
    'Color', style.colors.nmpc, 'LineWidth', 1.4, 'MaxHeadSize', 0.35);
text(ax, cg_x + 2.05*cos(chi) - 0.75, cg_y + 2.05*sin(chi) + 0.02, ...
    'V (v_x, v_y)', 'FontName', style.font_family, 'FontSize', 7.5, ...
    'Color', style.colors.nmpc, 'FontWeight', 'bold', 'HorizontalAlignment', 'right');

% Angle annotations: beta (between x_b and V), e_chi (between chi_tan and V), delta
b_arc = linspace(chi, psi, 25);
plot(ax, cg_x + 1.15*cos(b_arc), cg_y + 1.15*sin(b_arc), '-', 'Color', style.colors.nmpc, 'LineWidth', 1.0);
text(ax, cg_x + 1.35*cos((chi+psi)/2) - 0.12, cg_y + 1.35*sin((chi+psi)/2) + 0.08, ...
    '\beta', 'FontName', style.font_family, 'FontSize', 8.0, 'Color', style.colors.nmpc);

ec_arc = linspace(chi_tan, chi, 15);
plot(ax, cg_x + 1.55*cos(ec_arc), cg_y + 1.55*sin(ec_arc), '-', 'Color', style.colors.rl, 'LineWidth', 1.1);
text(ax, cg_x + 1.82*cos((chi_tan+chi)/2) + 0.08, cg_y + 1.82*sin((chi_tan+chi)/2) + 0.14, ...
    'e_\chi', 'FontName', style.font_family, 'FontSize', 8.0, 'Color', style.colors.rl, 'FontWeight', 'bold');

% Steer angle label near front axle
fx = cg_x + (L_car*0.35)*cos(psi);
fy = cg_y + (L_car*0.35)*sin(psi);
text(ax, fx + 0.4, fy - 0.4, '\delta < 0', 'FontName', style.font_family, ...
    'FontSize', 7.2, 'Color', style.colors.reference);

plot(ax, cg_x, cg_y, 'ko', 'MarkerFaceColor', style.colors.warning, 'MarkerSize', 4);

axis(ax, 'equal');
xlim(ax, [-0.8, 7.2]);
ylim(ax, [-0.6, 6.8]);
set(ax, 'XTick', [], 'YTick', []);
title(ax, '(a) Skidpad 5D Polar Error Geometry');
style.format_axes(ax);
grid(ax, 'off');
end

function draw_wheel(ax, cx, cy, psi, lx, ly, delta, col)
R_psi = [cos(psi), -sin(psi); sin(psi), cos(psi)];
pos = R_psi * [lx; ly] + [cx; cy];
ang = psi + delta;
wl = 0.28; ww = 0.10;
pts = [-wl, -ww; wl, -ww; wl, ww; -wl, ww]' * 0.5;
R_w = [cos(ang), -sin(ang); sin(ang), cos(ang)];
w_rot = R_w * pts + pos;
patch(ax, w_rot(1,:), w_rot(2,:), col, 'EdgeColor', col, 'LineWidth', 0.6);
end

% =========================================================================
% Helper: Load Exp 3 equilibrium results or provide smoke-test placeholder
% =========================================================================
function [eq, is_real] = load_exp03_data(spec_path, exp03_dir)
is_real = false;
eq = struct();

% Try loading from results/exp03_equilibrium/
cand_files = {
    fullfile(exp03_dir, 'exp03_equilibrium_summary.json'),
    fullfile(exp03_dir, 'equilibrium_sweep.json'),
    fullfile(exp03_dir, 'exp03_results.mat'),
    fullfile(exp03_dir, 'equilibrium_data.mat')
};

for k = 1:numel(cand_files)
    if exist(cand_files{k}, 'file') == 2
        try
            [~, ~, ext] = fileparts(cand_files{k});
            if strcmpi(ext, '.json')
                j = jsondecode(fileread(cand_files{k}));
                if isfield(j, 'V_sweep') && isfield(j.V_sweep, 'V_m_s')
                    eq.V_vec = j.V_sweep.V_m_s;
                    eq.beta_drift_deg = j.V_sweep.beta_drift_deg;
                    eq.delta_drift_deg = j.V_sweep.delta_drift_deg;
                    eq.beta_norm_deg = j.V_sweep.beta_norm_deg;
                    eq.eig_norm = j.nominal.eig_norm_real + 1i * j.nominal.eig_norm_imag;
                    eq.eig_drift = j.V_sweep.eig_drift_real + 1i * j.V_sweep.eig_drift_imag;
                    eq.eig_nom_drift = j.nominal.eig_drift_real + 1i * j.nominal.eig_drift_imag;
                    eq.nom_beta_deg = j.nominal.drift.beta_deg;
                    if isfield(j, 'nominal') && isfield(j.nominal, 'V_star_m_s')
                        eq.V_nom = j.nominal.V_star_m_s;
                    end
                    is_real = true;
                    fprintf('[plot_fig2_equilibrium] Loaded real Exp 3 data from %s\n', cand_files{k});
                    return;
                end
            elseif strcmpi(ext, '.mat')
                m = load(cand_files{k});
                if isfield(m, 'eq_plot_data')
                    eq = m.eq_plot_data;
                    is_real = true;
                    fprintf('[plot_fig2_equilibrium] Loaded real Exp 3 data from %s\n', cand_files{k});
                    return;
                end
            end
        catch ME
            warning('plot_fig2_equilibrium:LoadWarn', 'Could not parse %s: %s', cand_files{k}, ME.message);
        end
    end
end

% Check config/equilibrium_spec.json for nominal point at least
if exist(spec_path, 'file') == 2
    try
        sp = jsondecode(fileread(spec_path));
        if isfield(sp, 'nominal') && isfield(sp.nominal, 'drift')
            eq.nom_beta_deg = rad2deg(atan2(sp.nominal.drift.vy_star, sp.nominal.drift.vx_star));
        end
    catch
    end
end

% Fallback placeholder curves for pre-Exp3 smoke testing
fprintf('[plot_fig2_equilibrium] Exp 3 data not yet available; using smoke-test placeholder.\n');
eq.V_vec = 8:1:16;
eq.V_nom = 15.0;
eq.beta_drift_deg  = -12 - 1.8 * (eq.V_vec - 8);
eq.delta_drift_deg = -6  - 1.4 * (eq.V_vec - 8);
eq.beta_norm_deg   = -1.5 + 0.1 * (eq.V_vec - 8);
if ~isfield(eq, 'nom_beta_deg')
    eq.nom_beta_deg = -12.416;
end
eq.eig_norm = [-8.2 + 2.1i, -8.2 - 2.1i, -1.5];
eq.eig_drift = [1.4 + 0i, -2.5 + 0i, -9.0 + 0i, ...
                1.8 + 0i, -2.1 + 0i, -8.5 + 0i, ...
                1.1 + 0i, -2.9 + 0i, -9.6 + 0i];
eq.eig_nom_drift = [1.45 + 0i, -2.4 + 0i, -9.1 + 0i];
end
