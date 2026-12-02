function cache = prep_qp_base(H, A, opts)
%PREP_QP_BASE Pre-factorize constant dense QP matrices (H, A) for solve_qp_base.
%
%   cache = prep_qp_base(H, A)
%   cache = prep_qp_base(H, A, opts)
%
% Convenience entry point forwarding to solve_qp_base('prep', H, A, opts).

if nargin < 3 || isempty(opts)
    opts = struct();
end
cache = solve_qp_base('prep', H, A, opts);
end
