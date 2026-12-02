function [fig, out_paths] = plot_fig5_tier1_roa(varargin)
%PLOT_FIG5_TIER1_ROA Render IEEE Fig. 5 (Tier 1): LQR-5D vs Linear MPC 2D RoA.
%   Wrapper around plotting/plot_roa_2d.m reading real Exp 5A CSV grids:
%     - results/exp04_lqr/exp05a_roa_grid.csv
%     - results/exp05_linear_mpc/exp05a_roa_grid.csv
%   Falls back to synthetic smoke-test grid data if CSVs are not yet ready.

p = inputParser;
addParameter(p, 'Visible', 'off', @(s) ischar(s) || isstring(s));
addParameter(p, 'OutputPath', '/data/autonomous-drifting/results/ieee_figures/fig5_tier1_roa.pdf', @(s) ischar(s) || isstring(s));
addParameter(p, 'LqrCsv', '/data/autonomous-drifting/results/exp04_lqr/exp05a_roa_grid.csv', @(s) ischar(s) || isstring(s));
addParameter(p, 'LmpcCsv', '/data/autonomous-drifting/results/exp05_linear_mpc/exp05a_roa_grid.csv', @(s) ischar(s) || isstring(s));
addParameter(p, 'ExportPNG', true, @islogical);
parse(p, varargin{:});

lqr_csv = char(p.Results.LqrCsv);
lmpc_csv = char(p.Results.LmpcCsv);

if exist(lqr_csv, 'file') == 2 && exist(lmpc_csv, 'file') == 2
    specs(1) = struct('name', 'LQR-5D',     'color_key', 'lqr',        'data_path', lqr_csv);
    specs(2) = struct('name', 'Linear MPC', 'color_key', 'linear_mpc', 'data_path', lmpc_csv);
else
    fprintf('[plot_fig5_tier1_roa] Exp 5A CSVs not yet available; using smoke-test grid.\n');
    b_grid = -30:5:30; r_grid = -1.2:0.2:1.2;
    [B, R] = meshgrid(b_grid, r_grid);
    rec1 = (B./12).^2 + (R./0.5).^2 <= 1.0;
    T1 = 3.0 + 4.0*((B./12).^2 + (R./0.5).^2); T1(~rec1) = NaN;
    rec2 = (B./20).^2 + (R./0.8).^2 <= 1.0;
    T2 = 2.0 + 5.0*((B./20).^2 + (R./0.8).^2); T2(~rec2) = NaN;
    specs(1) = struct('name', 'LQR-5D',     'color_key', 'lqr',        ...
        'grid_data', struct('d_beta0_deg', B(:), 'd_r0_rad_s', R(:), 'recovered', rec1(:), 'T_rec_s', T1(:)));
    specs(2) = struct('name', 'Linear MPC', 'color_key', 'linear_mpc', ...
        'grid_data', struct('d_beta0_deg', B(:), 'd_r0_rad_s', R(:), 'recovered', rec2(:), 'T_rec_s', T2(:)));
end

[fig, out_paths] = plot_roa_2d(specs, ...
    'OutputPath', char(p.Results.OutputPath), ...
    'Visible', char(p.Results.Visible), ...
    'ExportPNG', p.Results.ExportPNG, ...
    'ShowOverlay', true);
end
