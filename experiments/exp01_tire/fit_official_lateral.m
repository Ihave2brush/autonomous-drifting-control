function [coefficients, reference, fit] = fit_official_lateral(settings)
%FIT_OFFICIAL_LATERAL Fit an odd four-coefficient law to official MF52 output.
% Requires Extended Tire Features only for acquiring the reference curves.
reference = official_lateral_reference(settings,2*settings.fit_intervals+1);
h = settings.derivative_step;
reference.training_indices = (1:2:numel(reference.alpha))';
reference.validation_indices = (2:2:numel(reference.alpha))';
a = reference.alpha(reference.training_indices);
y = reference.Fy(reference.training_indices);
scale = max(abs(y));
options = optimset('Display', 'off', 'MaxIter', 4000, ...
    'MaxFunEvals', 12000, 'TolX', 1e-10, 'TolFun', 1e-12);
starts = [8,1.3,-1; 12,1.5,0; 18,1.7,0.5];
best = Inf;
fit.attempts = zeros(size(starts,1),3);
for k = 1:size(starts,1)
    % B>0, 1<C<2, D>0 and E<1 are numerical fitting constraints.
    initial = [log(starts(k,1)), log((starts(k,2)-1)/(2-starts(k,2))), ...
        log(scale), log(1-starts(k,3))];
    objective = @(z) mean(((evaluate(decode(z),a)-y)/scale).^2);
    [z, value, flag, output] = fminsearch(objective, initial, options);
    fit.attempts(k,:) = [value, flag, output.funcCount];
    if flag > 0 && value < best
        best = value;
        coefficients = decode(z);
    end
end
assert(isfinite(best), 'All fits failed to converge.');
predicted = evaluate(coefficients,reference.alpha);
error = predicted-reference.Fy;
fit.rmse_n = sqrt(mean(error.^2));
fit.max_abs_error_n = max(abs(error));
fit.validation_rmse_n = sqrt(mean(error(reference.validation_indices).^2));
fit.validation_max_error_n = max(abs(error(reference.validation_indices)));
fit.normalized_rmse = fit.rmse_n / max(abs(reference.Fy));
fit.normalized_max_error = fit.max_abs_error_n / max(abs(reference.Fy));
fit.slope_relative_error = (coefficients.B*coefficients.C*coefficients.D ...
    -reference.cornering_stiffness)/reference.cornering_stiffness;
fit.training_points = numel(a);
fit.validation_points = numel(reference.validation_indices);
fit.options = options;
fit.starts = starts;
fit.predicted_Fy = predicted;
fit.error = error;
fit.derivative_step = h;
fit.objective = 'Unweighted normalized least squares against raw official Fy';
fit.constraints = 'B>0, 1<C<2, D>0, E<1';
end

function p = decode(z)
p = struct('B',exp(z(1)), 'C',1+1/(1+exp(-z(2))), ...
    'D',exp(z(3)), 'E',1-exp(z(4)));
end

function force = evaluate(p,alpha)
z = p.B .* alpha;
force = p.D .* sin(p.C .* atan(z-p.E.*(z-atan(z))));
end
