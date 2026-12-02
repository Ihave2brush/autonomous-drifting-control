function ref = official_lateral_reference(p,points)
%OFFICIAL_LATERAL_REFERENCE Query public MF52 solver; retain raw offset.
model = tireModel.builtin(p.model_name,p.model_type);
ref.model_name = p.model_name;
ref.model_type = p.model_type;
ref.limits = struct('FZMIN',model.FZMIN,'FZMAX',model.FZMAX, ...
    'ALPMIN',model.ALPMIN,'ALPMAX',model.ALPMAX, ...
    'CAMMIN',model.CAMMIN,'CAMMAX',model.CAMMAX,'VXLOW',model.VXLOW);
assert(p.Fz>=model.FZMIN && p.Fz<=model.FZMAX,'Reference load outside model bounds.');
% The project domain maps to [-alpha_max,+alpha_max] in ISO coordinates.
assert(-p.alpha_max>=model.ALPMIN && p.alpha_max<=model.ALPMAX);
assert(p.gamma>=model.CAMMIN && p.gamma<=model.CAMMAX && p.Vx>=model.VXLOW);
ref.alpha = linspace(-p.alpha_max,p.alpha_max,points)';
steps = [1e-5,1e-6,1e-7];
query = [ref.alpha; -steps'; 0; steps'];
data = tireData();
data.alpha = -query; % project heading-minus-velocity = -ISO velocity slip
n = numel(query);
data.Fz = p.Fz*ones(n,1);
data.kappa = zeros(n,1);
data.gamma = p.gamma*ones(n,1);
data.Vx = p.Vx*ones(n,1);
data.IP = p.pressure_pa*ones(n,1); % Pa-valued API input per official compute example
% Turn slip is zero. No wheel rotational dynamics or wheel speed is supplied.
data.psidot = zeros(n,1);
data = compute(model,data);
assert(data.CoordinateSystem=="ISO",'Unexpected reference coordinate system.');
assert(all(isfinite(data.Fy)) && isreal(data.Fy),'Invalid official output.');
ref.alpha_iso = data.alpha(1:points);
ref.Fy = data.Fy(1:points);
ref.Fy_zero = data.Fy(points+4);
ref.derivative_steps = steps;
ref.cornering_stiffness_steps = (data.Fy(points+5:points+7) ...
    -data.Fy(points+1:points+3))./(2*steps');
ref.cornering_stiffness = ref.cornering_stiffness_steps(2);
assert(ref.cornering_stiffness>0,'Reference force / angle signs require review.');
% Resolve the observed Pa/kPa documentation ambiguity for this MF52 query.
alternate = data;
alternate.IP = p.pressure_pa/1000*ones(n,1);
alternate = compute(model,alternate);
ref.pressure_input_pair = [p.pressure_pa,p.pressure_pa/1000];
ref.pressure_output_max_difference_n = max(abs(alternate.Fy-data.Fy));
ref.coordinate = 'ISO force axes, project alpha = -ISO alpha';
end
