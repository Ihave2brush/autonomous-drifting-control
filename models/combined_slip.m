function Fy = combined_slip(alpha, Fx, p, Fz)
%COMBINED_SLIP Simplified isotropic friction-circle lateral reduction.
% alpha [rad], Fx [N], Fy [N], Fz [N]. Fx is scalar or the size of alpha.
% Excess longitudinal demand is rejected, never silently saturated.
if nargin < 4
    Fz = p.Fz;
end
Fy0 = pacejka_lateral(alpha,p,Fz);
validateattributes(Fx, {'double'}, {'real','finite','nonempty'},mfilename,'Fx');
validateattributes(p.mu, {'double'}, {'real','finite','scalar','positive'});
if ~isscalar(Fx) && ~isequal(size(Fx),size(alpha))
    error('tire:InputSize','Fx must be scalar or have exactly the size of alpha.');
end
q = p.mu * Fz;
if ~isfinite(q)
    error('tire:NumericalFailure','mu*Fz must be finite.');
end
if any(abs(Fx(:)) > q)
    error('tire:LongitudinalLimit','abs(Fx) must not exceed mu*Fz = %.9g N.',q);
end
if Fz == 0
    Fy = zeros(size(alpha));
    return
end
% Enforce the pure-force envelope as well as the longitudinal constraint.
if p.D > q * (1 + 32*eps)
    error('tire:InconsistentEnvelope','D exceeds mu*Fz; choose a consistent parameter set.');
end
Fy = Fy0 .* sqrt(max(0,1-(Fx./q).^2));
end
