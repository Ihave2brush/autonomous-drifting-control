function [area_trapz, domain_area] = compute_roa_area_trapz(beta_grid, r_grid, rec_mat)
%COMPUTE_ROA_AREA_TRAPZ Domain-bounded 2D trapezoidal RoA area [deg*rad/s].
%
%   [area_trapz, domain_area] = compute_roa_area_trapz(beta_grid, r_grid, rec_mat)
%
%   Inputs:
%     beta_grid : 1 x N_b sorted vector of d_beta0 [deg] (e.g., -30:5:30)
%     r_grid    : 1 x N_r sorted vector of d_r0 [rad/s] (e.g., -1.2:0.2:1.2)
%     rec_mat   : N_r x N_b logical or numeric indicator matrix (1 = recovered, 0 = not)
%                 OR 1 x (N_r*N_b) / (N_r*N_b) x 1 vector ordered with outer loop over
%                 r_grid and inner loop over beta_grid (matching exp05a_roa_grid.csv).
%
%   Outputs:
%     area_trapz  : 2D trapezoidal integral of recovered indicator bounded strictly to
%                   [min(beta_grid), max(beta_grid)] x [min(r_grid), max(r_grid)].
%                   Interior nodes carry weight 1.0*db*dr, edge nodes 0.5*db*dr, and
%                   corner nodes 0.25*db*dr, so 0 <= area_trapz <= domain_area always.
%     domain_area : Total bounding rectangle area (max(beta)-min(beta))*(max(r)-min(r)),
%                   equal to 60.0 * 2.4 = 144.0 deg*rad/s for the frozen Exp 5A domain.

beta_vec = double(beta_grid(:)).';
r_vec    = double(r_grid(:)).';
n_b = numel(beta_vec);
n_r = numel(r_vec);

if isvector(rec_mat) && numel(rec_mat) == n_b * n_r
    % Rows in exp05a_roa_grid.csv iterate outer over r_grid, inner over beta_grid
    M = reshape(double(rec_mat(:)), n_b, n_r).';
else
    assert(isequal(size(rec_mat), [n_r, n_b]), ...
        'compute_roa_area_trapz:SizeMismatch', ...
        'Expected rec_mat of size [%d, %d], got [%d, %d].', ...
        n_r, n_b, size(rec_mat, 1), size(rec_mat, 2));
    M = double(rec_mat);
end

area_trapz  = trapz(r_vec, trapz(beta_vec, M, 2));
domain_area = (beta_vec(end) - beta_vec(1)) * (r_vec(end) - r_vec(1));
end
