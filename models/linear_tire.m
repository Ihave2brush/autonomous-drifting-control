function Fy = linear_tire(alpha,p,Fz)
%LINEAR_TIRE Origin-tangent baseline, restricted to the small-angle domain.
% alpha [rad], Fy [N]. Same sign and load contract as pacejka_lateral.
if nargin < 3
    Fz = p.Fz;
end
pacejka_lateral(alpha,p,Fz); % share parameter, size, finite and load validation
validateattributes(p.linear_alpha_max,{'double'},{'scalar','real','finite','positive'});
if any(abs(alpha(:)) > p.linear_alpha_max)
    error('tire:LinearRange','Linear baseline is limited to +/-%.6g rad.',p.linear_alpha_max);
end
Fy = (p.B*p.C*p.D).*alpha;
if Fz == 0
    Fy = zeros(size(alpha));
end
end
