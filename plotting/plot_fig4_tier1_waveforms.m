function [fig, out_paths] = plot_fig4_tier1_waveforms(varargin)
%PLOT_FIG4_TIER1_WAVEFORMS Render IEEE Fig. 4 (Tier 1): Closed-Loop Waveforms.
%   Double-column IEEE figure (7.16 in width x 5.60 in height), 5x2 layout:
%     Left column:  Exp 4B radial offset recovery (e_r0 = +3.0 m)
%     Right column: Exp 5B mid-run impulse disturbance (B1 spin-aggravate, t=5 s)
%     Rows: beta [deg], r [rad/s], e_r [m], delta [deg], Fx_r [kN]
%     Colors: LQR-5D (#0072B2), Linear MPC (#E69F00), Reference (#222222 dashed)
%             Actuator limits (#D55E00 dotted)

p = inputParser;
addParameter(p, 'Visible', 'off', @(s) ischar(s) || isstring(s));
addParameter(p, 'OutputPath', '/data/autonomous-drifting/results/ieee_figures/fig4_tier1_waveforms.pdf', @(s) ischar(s) || isstring(s));
addParameter(p, 'LqrDir', '/data/autonomous-drifting/results/exp04_lqr', @(s) ischar(s) || isstring(s));
addParameter(p, 'LmpcDir', '/data/autonomous-drifting/results/exp05_linear_mpc', @(s) ischar(s) || isstring(s));
addParameter(p, 'EqSpecPath', '/data/autonomous-drifting/config/equilibrium_spec.json', @(s) ischar(s) || isstring(s));
addParameter(p, 'VehPath', '/data/autonomous-drifting/config/vehicle_params.json', @(s) ischar(s) || isstring(s));
addParameter(p, 'ExportPNG', true, @islogical);
parse(p, varargin{:});

style = ieee_plot_style();

% Read equilibrium reference & actuator limits
beta_star_deg = -12.416; r_star = 0.600; delta_star_deg = -6.602; Fx_star_kN = 2.481;
if exist(char(p.Results.EqSpecPath), 'file') == 2
    eq = jsondecode(fileread(char(p.Results.EqSpecPath)));
    if isfield(eq, 'nominal') && isfield(eq.nominal, 'drift')
        dr = eq.nominal.drift;
        beta_star_deg = dr.beta_deg;
        r_star = dr.r_star;
        delta_star_deg = dr.delta_deg;
        Fx_star_kN = dr.Fx_r_N / 1000.0;
    end
end

delta_max_deg = 35.0; Fx_max_kN = 8.5;
if exist(char(p.Results.VehPath), 'file') == 2
    vp = jsondecode(fileread(char(p.Results.VehPath)));
    if isfield(vp, 'actuators')
        if isfield(vp.actuators, 'delta_max_deg'), delta_max_deg = vp.actuators.delta_max_deg; end
        if isfield(vp.actuators, 'Fx_r_max_cap_N'), Fx_max_kN = vp.actuators.Fx_r_max_cap_N / 1000.0; end
    end
end

% Load Exp 4B (+3m) and Exp 5B (B1) timeseries
lqr_dir = char(p.Results.LqrDir);
lmpc_dir = char(p.Results.LmpcDir);

c1_lqr  = find_ts(lqr_dir,  {'LQR-5D', 'LQR_5D', 'lqr5d'}, {'4B_outer', 'p3m'});
c1_lmpc = find_ts(lmpc_dir, {'Linear-MPC', 'Linear_MPC', 'LMPC', 'lmpc'}, {'4B_outer', 'p3m'});
c2_lqr  = find_ts(lqr_dir,  {'LQR-5D', 'LQR_5D', 'lqr5d'}, {'5B_B1', 'B1_spin', '5b_b1'});
c2_lmpc = find_ts(lmpc_dir, {'Linear-MPC', 'Linear_MPC', 'LMPC', 'lmpc'}, {'5B_B1', 'B1_spin', '5b_b1'});

is_real = ~isempty(c1_lqr) && ~isempty(c1_lmpc) && ~isempty(c2_lqr) && ~isempty(c2_lmpc);
if ~is_real
    fprintf('[plot_fig4_tier1_waveforms] Tier 1 CSVs not yet available; using smoke-test data.\n');
    [c1_lqr, c1_lmpc] = make_dummy_ts(beta_star_deg, r_star, delta_star_deg, Fx_star_kN, '4B');
    [c2_lqr, c2_lmpc] = make_dummy_ts(beta_star_deg, r_star, delta_star_deg, Fx_star_kN, '5B');
end

% -------------------------------------------------------------------------
% Create IEEE Double-Column Figure (7.16 in x 5.60 in)
% -------------------------------------------------------------------------
fig_width = style.width_double;
fig_height = 5.60;
fig = figure('Visible', char(p.Results.Visible), 'Color', 'w', ...
    'Units', 'inches', 'Position', [1, 1, fig_width, fig_height], ...
    'PaperUnits', 'inches', 'PaperSize', [fig_width, fig_height], ...
    'PaperPosition', [0, 0, fig_width, fig_height]);

tlo = tiledlayout(fig, 5, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ylabels = {'\beta [deg]', 'r [rad/s]', 'e_r [m]', '\delta [deg]', 'F_{x,r} [kN]'};
refs = [beta_star_deg, r_star, 0.0, delta_star_deg, Fx_star_kN];
col_titles = {'(a) Exp 4B: Radial Offset (e_{r,0}=+3 m)', '(b) Exp 5B: Mid-Run Impulse (t=5 s)'};
if ~is_real
    col_titles = {'(a) Exp 4B [SMOKE PLACEHOLDER]', '(b) Exp 5B [SMOKE PLACEHOLDER]'};
end

datasets = {c1_lqr, c1_lmpc; c2_lqr, c2_lmpc};

for row = 1:5
    for col = 1:2
        tile_idx = (row - 1) * 2 + col;
        ax = nexttile(tlo, tile_idx);
        hold(ax, 'on');
        
        d_lqr = datasets{col, 1};
        d_lmpc = datasets{col, 2};
        
        y_lqr = extract_channel(d_lqr, row);
        y_lmpc = extract_channel(d_lmpc, row);
        
        yline(ax, refs(row), '--', 'Color', style.colors.reference, 'LineWidth', 0.9, ...
            'DisplayName', 'Equilibrium');
        plot(ax, d_lqr.t_s, y_lqr, '-', 'Color', style.colors.lqr, ...
            'LineWidth', style.linewidth_main, 'DisplayName', 'LQR-5D');
        plot(ax, d_lmpc.t_s, y_lmpc, '--', 'Color', style.colors.linear_mpc, ...
            'LineWidth', style.linewidth_main, 'DisplayName', 'Linear MPC');
        
        if col == 2
            xline(ax, 5.0, ':', 'Color', style.colors.warning, 'LineWidth', 0.9, 'HandleVisibility', 'off');
        end
        
        % Mark actuator limits on rows 4 and 5
        if row == 4
            yline(ax,  delta_max_deg, ':', 'Color', style.colors.warning, 'LineWidth', 0.8, 'HandleVisibility', 'off');
            yline(ax, -delta_max_deg, ':', 'Color', style.colors.warning, 'LineWidth', 0.8, 'HandleVisibility', 'off');
        elseif row == 5
            yline(ax, 0.0,       ':', 'Color', style.colors.warning, 'LineWidth', 0.8, 'HandleVisibility', 'off');
            yline(ax, Fx_max_kN, ':', 'Color', style.colors.warning, 'LineWidth', 0.8, 'HandleVisibility', 'off');
        end
        
        xlim(ax, [0, 20]);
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
        if row == 1 && col == 2
            lgd = legend(ax, 'Location', 'northeast');
            style.format_legend(lgd);
            set(lgd, 'FontSize', 7.0);
        end
        style.format_axes(ax);
    end
end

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

function [dlqr, dlmpc] = make_dummy_ts(b_s, r_s, d_s, fx_s, mode)
t = (0:0.02:20)';
if strcmp(mode, '4B')
    er1 = 3.0 * exp(-0.45*t); er2 = 3.0 * exp(-0.55*t);
    b1 = b_s + 2.0*exp(-0.5*t).*sin(t); b2 = b_s + 1.5*exp(-0.6*t).*sin(t);
else
    u = double(t >= 5.0); tp = max(0, t - 5.0);
    er1 = u .* (0.8 * exp(-0.4*tp) .* sin(1.5*tp));
    er2 = u .* (0.5 * exp(-0.5*tp) .* sin(1.5*tp));
    b1 = b_s - u .* (12.0 * exp(-0.7*tp));
    b2 = b_s - u .* (12.0 * exp(-0.9*tp));
end
r1 = r_s + 0.1*(b1 - b_s)/10; r2 = r_s + 0.1*(b2 - b_s)/10;
d1 = deg2rad(d_s + 0.6*(b1 - b_s)); d2 = deg2rad(d_s + 0.7*(b2 - b_s));
fx1 = (fx_s - 0.1*(b1 - b_s)) * 1000; fx2 = (fx_s - 0.12*(b2 - b_s)) * 1000;

dlqr = table(t, b1, r1, er1, d1, fx1, 'VariableNames', {'t_s','beta_deg','r_rad_s','e_r_m','delta_applied_rad','Fx_r_applied_N'});
dlmpc = table(t, b2, r2, er2, d2, fx2, 'VariableNames', {'t_s','beta_deg','r_rad_s','e_r_m','delta_applied_rad','Fx_r_applied_N'});
end
