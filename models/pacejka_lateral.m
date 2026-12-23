function Fy0 = pacejka_lateral(alpha, p, Fz)
%PACEJKA_LATERAL Odd pure-lateral Magic Formula at a fixed reference load.
% alpha [rad] = -atan2(vy_tire,vx_tire), x forward / y left / z up.
% Fy0 [N] is ground-on-tire force along +y. Fz is a nonnegative magnitude.
% Only p.Fz and zero load are supported; no unvalidated load scaling.
if nargin < 3
    Fz = p.Fz;
end
validateattributes(alpha, {'double'}, {'real','finite','nonempty'}, mfilename,'alpha');
validateattributes(p, {'struct'}, {'scalar'}, mfilename,'p');
validateattributes(p.B, {'double'}, {'real','finite','scalar','positive'});
validateattributes(p.C, {'double'}, {'real','finite','scalar','>',0,'<',2});
validateattributes(p.D, {'double'}, {'real','finite','scalar','nonnegative'});
validateattributes(p.E, {'double'}, {'real','finite','scalar','<=',1});
validateattributes(p.Fz, {'double'}, {'real','finite','scalar','positive'});
validateattributes(p.alpha_max, {'double'}, {'real','finite','scalar','positive'});
validateattributes(Fz, {'double'}, {'real','finite','scalar','nonnegative'},mfilename,'Fz');
if any(abs(alpha(:)) > p.alpha_max)
    error('tire:AlphaRange','alpha exceeds the fitted range +/-%.6g rad.',p.alpha_max);
end
if Fz == 0
    Fy0 = zeros(size(alpha));
    return
end
if Fz ~= p.Fz
    error('tire:LoadRange','Only zero load or the fitted single-tire load %.6g N is supported.',p.Fz);
end
z = p.B .* alpha;
Fy0 = p.D .* sin(p.C .* atan(z - p.E .* (z - atan(z))));
if any(~isfinite(Fy0(:))) || ~isreal(Fy0)
    error('tire:NumericalFailure','The supplied parameters produced nonfinite tire force.');
end
end
