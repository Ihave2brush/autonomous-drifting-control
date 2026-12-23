function s = exp01_settings()
%EXP01_SETTINGS Numerical contract fixed before this S1's formal runs.
% Rationale and acknowledgement of legacy outputs: docs/s1_validation_protocol.md.
s.fit_rmse_fz_fraction = 0.04;
s.fit_max_error_fz_fraction = 0.06;
s.fit_slope_relative = 0.01;
s.linear_error_fraction = 0.02;
s.official_slope_convergence_relative = 1e-6;
s.coefficient_relative = 1e-5;
s.force_squared_eps_multiplier = 128;
s.grid_metric_abs_n = 0.5;
s.repeat_relative = 1e-6;
s.reference_dense_points = 3201;
s.circle_alpha_points = 301;
s.circle_utilization_points = 121;
s.protocol = 'docs/s1_validation_protocol.md';
end
