function p = tire_parameters()
%TIRE_PARAMETERS Fixed-condition single-tire MF52 surrogate, SI units.
% Source and fitting limitations: docs/vehicle_parameter_sources.md.
% Coefficients fitted to official output, not exported hidden MF parameters.
p.model_name = "Mid-size passenger car 235/45R18";
p.model_type = "MF52";
p.B = 14.398373969811502;       % rad^-1
p.C = 1.4640070848760274;       % dimensionless
p.D = 4679.9874585951775;       % N
p.E = -1.6270929866324009;      % dimensionless
p.Fz = 4300;                    % N, one tire, selected operating condition
p.mu = p.D / p.Fz;             % effective lateral peak; isotropic circle assumed
p.alpha_max = 0.3239;          % rad, symmetric subset of official ISO bounds
p.gamma = 0;                   % rad, selected zero-camber condition
p.Vx = 27.78;                  % m/s, selected reference speed
p.pressure_pa = 262000;        % Pa, supplied per official compute example convention
p.fit_intervals = 800;         % 801 training + 800 interleaved validation points
p.derivative_step = 1e-6;      % rad, numerical central-difference step
p.utilization = [0, 0.25, 0.5, 0.75, 0.9, 1.0];
p.source_url = "https://www.mathworks.com/help/vdynblks/ug/tiremodel.builtin.html";
p.linear_alpha_max = 0.01;    % rad, linear comparison domain
p.source_version = "R2026a / Extended Tire Features 26.1.3 / MF52";
end
