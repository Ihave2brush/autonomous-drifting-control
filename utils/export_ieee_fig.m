function [pdf_path, png_path] = export_ieee_fig(fig, output_path, varargin)
%EXPORT_IEEE_FIG Export publication-quality vector PDF and high-DPI PNG preview.
%
%   Syntax:
%     export_ieee_fig(fig, output_path)
%     export_ieee_fig(fig, output_path, 'ExportPNG', true, 'Resolution', 300)
%     [pdf_path, png_path] = export_ieee_fig(...)
%
%   Parameters:
%     fig: Figure handle (defaults to gcf if empty)
%     output_path: Target path string (e.g. 'results/ieee_figures/fig1_tire.pdf')
%     'ExportPNG': Logical flag to also export PNG preview (default: true)
%     'Resolution': Integer DPI for PNG export (default: 300)
%     'ContentType': Content type for PDF ('vector' or 'image', default: 'vector')
%     'BackgroundColor': Figure background color (default: 'white')

p = inputParser;
addRequired(p, 'fig', @(h) isempty(h) || ishghandle(h));
addRequired(p, 'output_path', @(s) ischar(s) || isstring(s));
addParameter(p, 'ExportPNG', true, @islogical);
addParameter(p, 'Resolution', 300, @(x) isnumeric(x) && isscalar(x) && x > 0);
addParameter(p, 'ContentType', 'vector', @(s) ischar(s) || isstring(s));
addParameter(p, 'BackgroundColor', 'white', @(s) ischar(s) || isstring(s));
parse(p, fig, char(output_path), varargin{:});

if isempty(p.Results.fig)
    fig_handle = gcf;
else
    fig_handle = p.Results.fig;
end

raw_path = char(p.Results.output_path);
[out_dir, base_name, ~] = fileparts(raw_path);
if isempty(out_dir)
    out_dir = '.';
end
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

pdf_path = fullfile(out_dir, [base_name, '.pdf']);
png_path = fullfile(out_dir, [base_name, '.png']);

% Finalize all headless rendering operations
drawnow;

% 1. Export vector PDF (primary IEEE submission format)
exportgraphics(fig_handle, pdf_path, ...
    'ContentType', char(p.Results.ContentType), ...
    'BackgroundColor', char(p.Results.BackgroundColor));
fprintf('[export_ieee_fig] Exported vector PDF: %s\n', pdf_path);

% 2. Export high-DPI PNG preview (for quick visual verification)
if p.Results.ExportPNG
    exportgraphics(fig_handle, png_path, ...
        'Resolution', p.Results.Resolution, ...
        'BackgroundColor', char(p.Results.BackgroundColor));
    fprintf('[export_ieee_fig] Exported high-DPI PNG preview: %s\n', png_path);
end
end
