function outputDir = run_exp01()
%RUN_EXP01 Reproduce S1 reference fit, experiments and numerical validation.
% Call from any working directory after adding this function's directory.
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
oldPath = path;
pathCleanup = onCleanup(@() path(oldPath));
addpath(fullfile(root,'config'),fullfile(root,'models'), ...
    fullfile(root,'experiments','exp01_tire'));
p = tire_parameters();
s = exp01_settings();
timestamp = char(datetime('now','TimeZone','UTC','Format',"yyyyMMdd'T'HHmmssSSS'Z'"));
[~,suffix] = fileparts(tempname);
runId = [timestamp '_' suffix(end-7:end)];
outputDir = fullfile(root,'results','exp01_tire',runId);
assert(~isfolder(outputDir),'Run directory already exists.');
mkdir(outputDir);
mkdir(fullfile(outputDir,'figures'));
metadata = initialize_metadata(root,runId,outputDir);
config = struct('schema_version','1.0','record_kind','executed_config', ...
    'model',struct('name',p.model_name,'version',p.source_version, ...
    'coordinate_convention','x forward, y left, z up; alpha=-atan2(vy,vx)', ...
    'wheel_or_axle','single_tire'), 'parameters',p, 'numerics',s, ...
    'scenario','Fixed-condition pure lateral and specified longitudinal force sweep', ...
    'initial_conditions','Not applicable: static algebraic force evaluation', ...
    'inputs_and_limits',struct('alpha_rad',[-p.alpha_max,p.alpha_max], ...
    'Fz_N',p.Fz,'Fx_N',[-p.mu*p.Fz,p.mu*p.Fz]), ...
    'random_seed',NaN,'randomness_reason','Deterministic grids and optimization starts');
config.numerics.method = 'Static evaluation; fminsearch for reference fitting';
config.numerics.step_size_s = NaN;
config.numerics.controller_period_s = NaN;
config.numerics.time_not_applicable_reason = 'No time integration or controller in S1';
config.numerics.solver_settings = struct('solver','fminsearch', ...
    'MaxIter',4000,'MaxFunEvals',12000,'TolX',1e-10,'TolFun',1e-12, ...
    'starts_B_C_E',[8,1.3,-1;12,1.5,0;18,1.7,0.5]);
config.parameter_sources = table2struct(readtable( ...
    fullfile(root,'config','parameter_registry.csv'),'TextType','string'));
config.parameter_source_evidence = 'source_snapshot/config/parameter_registry.csv';
write_json(fullfile(outputDir,'config.json'),config);
write_json(fullfile(outputDir,'metadata.json'),metadata);
metrics = struct('schema_version','1.0','record_kind','executed_metrics', ...
    'status','running','metrics',[]);
write_json(fullfile(outputDir,'metrics.json'),metrics);
try
    [c,reference,fit] = fit_official_lateral(p);
    dense = official_lateral_reference(p,s.reference_dense_points);
    names = {'B','C','D','E'};
    coefficientDifference = zeros(1,4);
    for k=1:4
        coefficientDifference(k) = abs(c.(names{k})-p.(names{k}))/max(1,abs(p.(names{k})));
    end
    % Evaluate the configured model, which is what downstream callers use.
    alpha = reference.alpha;
    pure = pacejka_lateral(alpha,p);
    linearAlpha = linspace(-p.linear_alpha_max,p.linear_alpha_max,201)';
    linearForce = linear_tire(linearAlpha,p);
    combined = zeros(numel(alpha),numel(p.utilization));
    for k=1:numel(p.utilization)
        combined(:,k) = combined_slip(alpha,p.utilization(k)*p.mu*p.Fz,p);
    end
    [circleAlpha,circleUtilization] = ndgrid( ...
        linspace(-p.alpha_max,p.alpha_max,s.circle_alpha_points), ...
        linspace(-1,1,s.circle_utilization_points));
    circleFx = circleUtilization*p.mu*p.Fz;
    circleFy = combined_slip(circleAlpha,circleFx,p);
    [peakAlpha,negativePeak] = fminbnd(@(a)-pacejka_lateral(a,p),0,p.alpha_max, ...
        optimset('TolX',1e-12,'Display','off'));
    values = evaluate_metrics(p,s,c,reference,fit,dense,pure, ...
        linearAlpha,linearForce,circleFx,circleFy,coefficientDifference,peakAlpha,-negativePeak);
    metrics.metrics = values;
    result = runtests(fullfile(root,'tests','test_tire_model.m'));
    testTable = table(string({result.Name})',[result.Passed]',[result.Failed]', ...
        [result.Incomplete]',[result.Duration]', ...
        'VariableNames',{'name','passed','failed','incomplete','duration_s'});
    writetable(testTable,fullfile(outputDir,'tests.csv'));
    metadata.test_status = 'failed';
    if all([result.Passed]) && ~any([result.Incomplete])
        metadata.test_status = 'passed';
    end
    metrics.test_count = numel(result);
    metrics.tests_passed = sum([result.Passed]);
    metrics.tests_failed = sum([result.Failed]);
    metrics.tests_incomplete = sum([result.Incomplete]);
    metrics.status = 'failed';
    if all(strcmp({values.status},'pass')) && strcmp(metadata.test_status,'passed')
        metrics.status = 'passed';
    end
    plot_exp01(outputDir,runId,p,reference,fit,alpha,pure, ...
        linearAlpha,linearForce,combined,circleFx,circleFy,circleAlpha,peakAlpha);
    save(fullfile(outputDir,'results.mat'),'p','s','c','reference','fit','dense', ...
        'alpha','pure','linearAlpha','linearForce','combined', ...
        'circleAlpha','circleUtilization','circleFx','circleFy','peakAlpha','values','testTable');
    metadata.result_file_locations.numerical = 'results.mat';
    metadata.result_file_locations.figures = {'figures/exp01a_pure_lateral.png', ...
        'figures/exp01b_combined_slip.png','figures/exp01c_friction_circle.png'};
    metadata.result_file_locations.tests = 'tests.csv';
    metadata.official_limits = reference.limits;
    metadata.reference_curve_kind = 'Official solver output, not measured tire data';
    metadata.termination_reason = metrics.status;
    metadata.finished_at = utc_time();
    metadata.artifact_hashes = struct('results_mat',file_sha256(fullfile(outputDir,'results.mat')), ...
        'official_reference_grid', 'Numeric arrays reference and dense in results.mat');
    for k=1:numel(metadata.result_file_locations.figures)
        metadata.artifact_hashes.(['figure' num2str(k)]) = file_sha256( ...
            fullfile(outputDir,metadata.result_file_locations.figures{k}));
    end
    write_json(fullfile(outputDir,'metrics.json'),metrics);
    write_json(fullfile(outputDir,'metadata.json'),metadata);
    write_summary(outputDir,metadata,metrics,p,fit,reference);
    fprintf('RUN_ID %s\nOUTPUT_DIR %s\nSTATUS %s\n',runId,outputDir,metrics.status);
    assert(strcmp(metrics.status,'passed'),'exp01:ValidationFailed', ...
        'S1 validation failed. Evidence preserved in %s.',outputDir);
catch err
    metadata.finished_at = utc_time();
    metadata.termination_reason = ['failed: ' err.identifier ' ' err.message];
    write_json(fullfile(outputDir,'metadata.json'),metadata);
    if strcmp(metrics.status,'running')
        metrics.status = 'failed';
        write_json(fullfile(outputDir,'metrics.json'),metrics);
    end
    fid=fopen(fullfile(outputDir,'failure.txt'),'w');
    fprintf(fid,'%s',getReport(err,'extended','hyperlinks','off')); fclose(fid);
    rethrow(err)
end
end

function entries = evaluate_metrics(p,s,c,ref,fit,dense,pure,la,lf,Fx,Fy,cd,pa,pf)
err = pure-ref.Fy;
de = pacejka_lateral(dense.alpha,p)-dense.Fy;
rmse = sqrt(mean(err.^2));
vrmse = sqrt(mean(err(ref.validation_indices).^2));
vmax = max(abs(err(ref.validation_indices)));
slope = p.B*p.C*p.D;
maxForceSquaredExcess = max(Fx(:).^2+Fy(:).^2-(p.mu*p.Fz)^2);
forceTolerance = s.force_squared_eps_multiplier*eps*(p.mu*p.Fz)^2;
entries = [ ...
    entry('official_rmse','RMSE against raw official Fy','N',rmse,s.fit_rmse_fz_fraction*p.Fz,'Fixed 4% Fz approximation budget'), ...
    entry('official_max_error','Maximum absolute raw official force error','N',max(abs(err)),s.fit_max_error_fz_fraction*p.Fz,'Fixed 6% Fz approximation budget'), ...
    entry('validation_rmse','RMSE on held-out interleaved points','N',vrmse,s.fit_rmse_fz_fraction*p.Fz,'Same predeclared force budget'), ...
    entry('validation_max_error','Maximum held-out error','N',vmax,s.fit_max_error_fz_fraction*p.Fz,'Same predeclared force budget'), ...
    entry('slope_relative_error','abs(BCD/Kofficial-1)','1',abs(slope/ref.cornering_stiffness-1),s.fit_slope_relative,'1% local stiffness budget'), ...
    entry('official_slope_convergence','Relative change at h=1e-6 and 1e-7','1',abs(diff(ref.cornering_stiffness_steps(2:3)))/ref.cornering_stiffness,s.official_slope_convergence_relative,'Finite-difference truncation/signed force consistency'), ...
    entry('coefficient_reproduction','Maximum scaled difference from stored B C D E','1',max(cd),s.coefficient_relative,'Deterministic multi-start solver tolerance'), ...
    entry('linear_small_angle_error','max abs(linear-pure) / (BCD*alpha_linear_max)','1',max(abs(lf-pacejka_lateral(la,p)))/(slope*p.linear_alpha_max),s.linear_error_fraction,'2% tangent-force budget on declared local domain'), ...
    entry('dense_rmse_change','Absolute RMSE change on doubled official grid','N',abs(sqrt(mean(de.^2))-rmse),s.grid_metric_abs_n,'0.5 N numerical resolution budget'), ...
    entry('dense_max_error_change','Absolute max error change on doubled grid','N',abs(max(abs(de))-max(abs(err))),s.grid_metric_abs_n,'0.5 N numerical resolution budget'), ...
    entry('friction_circle_excess','max(Fx^2+Fy^2-q^2)','N^2',maxForceSquaredExcess,forceTolerance,'128*eps*q^2 roundoff only'), ...
    entry('pure_envelope_excess','max abs(Fy0)-q','N',max(abs(pure))-p.mu*p.Fz,64*eps*p.D,'Pure-force envelope before combination'), ...
    entry('pressure_api_discrepancy','MF52 Fy change for Pa/kPa-valued API inputs','N',ref.pressure_output_max_difference_n,64*eps*p.D,'Resolve documentation unit ambiguity for this query')];
% Descriptive values are stored separately in definitions of their metrics.
entries(end+1) = entry('peak_force','Optimized pure-lateral peak; compared with D','N',abs(pf-p.D),1e-7*p.D,'Peak numerical optimizer tolerance');
entries(end).observed_peak_n = pf;
% Preserve a consistent struct array schema for JSON.
for k=1:numel(entries)-1, entries(k).observed_peak_n = NaN; end
entries(end).peak_alpha_rad = pa;
for k=1:numel(entries)-1, entries(k).peak_alpha_rad = NaN; end
assert(all(isfinite([c.B,c.C,c.D,c.E,fit.rmse_n])));
end

function x = entry(name,definition,unit,value,threshold,basis)
x = struct('name',name,'definition',definition,'unit',unit,'value',value, ...
    'evaluation_window','Fixed S1 operating condition and declared alpha grid', ...
    'threshold',threshold,'threshold_basis',basis,'status','fail');
if isfinite(value) && value<=threshold
    x.status='pass';
end
end

function m = initialize_metadata(root,runId,out)
m.schema_version='1.0'; m.record_kind='executed_run'; m.experiment_id='exp01_tire';
m.run_id=runId; m.timestamp=utc_time(); m.started_at=m.timestamp; m.finished_at=[];
[status,hash]=system(sprintf('git -C "%s" rev-parse HEAD',root));
assert(status==0,'Git revision unavailable.');
[status,gitStatus]=system(sprintf('git -C "%s" status --porcelain=v1',root));
assert(status==0);
m.git=struct('commit_hash',strtrim(hash),'dirty',~isempty(strtrim(gitStatus)), ...
    'dirty_snapshot_location','source_snapshot','unborn_reason',[]);
m.matlab_version=version;
a=matlab.addons.installedAddons;
m.toolboxes_used=table2struct(a(contains(a.Name,'Extended Tire Features') | ...
    a.Name=="Vehicle Dynamics Blockset",1:3));
m.dependencies = 'MATLAB base functions; Vehicle Dynamics Blockset and Extended Tire Features for reference acquisition';
m.execution_command="addpath('/data/autonomous-drifting/experiments/exp01_tire'); run_exp01";
m.execution_hardware=struct('platform',computer,'architecture',computer('arch'));
m.random_seed=NaN; m.randomness_reason='No stochastic simulation or randomized optimizer';
m.termination_reason='running'; m.test_status='not_run';
m.result_file_locations=struct('config','config.json','metrics','metrics.json', ...
    'numerical',[],'figures',{{}},'summary','summary.md');
m.known_limitations={'Single tire at Fz=4300 N only', ...
    'Odd four-coefficient fit omits official offset and asymmetry', ...
    'Isotropic force circle assumes longitudinal capacity equals fitted lateral D', ...
    'IP documentation uses inconsistent units; MF52 input invariance checked', ...
    'No physical measurement or vehicle/controller validation'};
files={'config/tire_parameters.m','config/exp01_settings.m','config/parameter_registry.csv', ...
    'models/pacejka_lateral.m','models/linear_tire.m','models/combined_slip.m', ...
    'tests/test_tire_model.m','experiments/exp01_tire/run_exp01.m', ...
    'experiments/exp01_tire/fit_official_lateral.m', ...
    'experiments/exp01_tire/official_lateral_reference.m', ...
    'experiments/exp01_tire/file_sha256.m','experiments/exp01_tire/plot_exp01.m', ...
    'experiments/exp01_tire/compare_exp01_runs.m','docs/s1_validation_protocol.md'};
manifest=struct('path',{},'sha256',{});
for k=1:numel(files)
    target=fullfile(out,'source_snapshot',files{k});
    if ~isfolder(fileparts(target)), mkdir(fileparts(target)); end
    copyfile(fullfile(root,files{k}),target);
    manifest(k)=struct('path',files{k},'sha256',file_sha256(target));
end
write_json(fullfile(out,'source_manifest.json'),manifest);
fid=fopen(fullfile(out,'git_status.txt'),'w');fprintf(fid,'%s',gitStatus);fclose(fid);
[~,diffText]=system(sprintf('git -C "%s" diff --binary -- config models tests experiments',root));
fid=fopen(fullfile(out,'source_diff.txt'),'w');fprintf(fid,'%s',diffText);fclose(fid);
m.official_api_path=which('tireModel');
m.official_api_sha256=file_sha256(which('tireModel'));
end

function write_summary(out,m,metrics,p,fit,ref)
fid=fopen(fullfile(out,'summary.md'),'w','n','UTF-8');cleanup=onCleanup(@() fclose(fid));
fprintf(fid,'# Experiment 1 run summary\n\nRun `%s`\n\nStatus **%s**\n\n',m.run_id,metrics.status);
fprintf(fid,'Official source `%s`, %s, single tire at %.0f N. MATLAB %s.\n\n',p.model_name,p.model_type,p.Fz,m.matlab_version);
fprintf(fid,'Raw official zero-angle Fy %.6f N. Configured simplified RMSE %.6f N and maximum error %.6f N.\n\n',ref.Fy_zero,fit.rmse_n,fit.max_abs_error_n);
fprintf(fid,'Numerical tests passed %d / %d, failed %d, incomplete %d.\n\n',metrics.tests_passed,metrics.test_count,metrics.tests_failed,metrics.tests_incomplete);
fprintf(fid,'| Metric | Value | Unit | Threshold | Status |\n| --- | ---: | --- | ---: | --- |\n');
for k=1:numel(metrics.metrics)
 x=metrics.metrics(k);fprintf(fid,'| %s | %.12g | %s | %.12g | %s |\n',x.name,x.value,x.unit,x.threshold,x.status);
end
fprintf(fid,'\n## Reproduce\n\n```matlab\n%s\n```\n\n',m.execution_command);
fprintf(fid,'See [settings](config.json), [metadata](metadata.json), [metrics](metrics.json), [tests](tests.csv), [numeric arrays](results.mat).\n\n');
for k=1:numel(m.result_file_locations.figures)
 x=m.result_file_locations.figures{k};fprintf(fid,'- [Figure %d](%s)\n',k,x);
end
fprintf(fid,'\n## Limitations\n\n');
for k=1:numel(m.known_limitations),fprintf(fid,'- %s\n',m.known_limitations{k});end
fprintf(fid,'\nTermination %s. Prior commit `%s`; exact run source is preserved in source_snapshot and source_manifest.json.\n',m.termination_reason,m.git.commit_hash);
end

function text = utc_time()
text=char(datetime('now','TimeZone','UTC','Format',"yyyy-MM-dd'T'HH:mm:ss.SSSXXX"));
end

function write_json(file,value)
fid=fopen(file,'w','n','UTF-8');assert(fid>=0);cleanup=onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',jsonencode(value,'PrettyPrint',true));
end
