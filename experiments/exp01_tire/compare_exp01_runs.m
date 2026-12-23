function report = compare_exp01_runs(firstDir,secondDir)
%COMPARE_EXP01_RUNS Compare successful independent-process S1 runs.
% Preserves a JSON report inside the second run; no metric is overwritten.
firstConfig = jsondecode(fileread(fullfile(firstDir,'config.json')));
secondConfig = jsondecode(fileread(fullfile(secondDir,'config.json')));
a = jsondecode(fileread(fullfile(firstDir,'metrics.json')));
b = jsondecode(fileread(fullfile(secondDir,'metrics.json')));
ma = jsondecode(fileread(fullfile(firstDir,'metadata.json')));
mb = jsondecode(fileread(fullfile(secondDir,'metadata.json')));
assert(strcmp(a.status,'passed') && strcmp(b.status,'passed'),'Both runs must pass first.');
assert(isequaln(firstConfig,secondConfig),'Configs differ.');
assert(strcmp(ma.matlab_version,mb.matlab_version),'MATLAB versions differ.');
assert(isequal(ma.toolboxes_used,mb.toolboxes_used),'Reference package versions differ.');
assert(isequal(jsondecode(fileread(fullfile(firstDir,'source_manifest.json'))), ...
    jsondecode(fileread(fullfile(secondDir,'source_manifest.json')))), ...
    'Run source snapshots differ.');
assert(isequal({a.metrics.name},{b.metrics.name}),'Metric definitions differ.');
tolerance = firstConfig.numerics.repeat_relative;
changes = abs([a.metrics.value]-[b.metrics.value]);
scaledChanges = changes./max(1,abs([a.metrics.value]));
first = load(fullfile(firstDir,'results.mat'));
second = load(fullfile(secondDir,'results.mat'));
fields = {'alpha','pure','linearAlpha','linearForce','combined','circleFx','circleFy'};
arrayDifference = zeros(size(fields));
for k=1:numel(fields)
    x=first.(fields{k});y=second.(fields{k});
    assert(isequal(size(x),size(y)),'Array shapes differ.');
    arrayDifference(k) = max(abs(x(:)-y(:))./max(1,abs(x(:))));
end
referenceDifference = max(abs(first.reference.Fy-second.reference.Fy));
denseDifference = max(abs(first.dense.Fy-second.dense.Fy));
report.schema_version='1.0';
report.first_run=ma.run_id;report.second_run=mb.run_id;
report.definition='abs(second-first)/max(1,abs(first))';
report.threshold=tolerance;
report.threshold_basis='Predeclared deterministic independent-process reproducibility tolerance';
report.metric_names={a.metrics.name};report.metric_scaled_difference=scaledChanges;
report.array_names=fields;report.array_scaled_difference=arrayDifference;
report.reference_max_abs_difference_n=referenceDifference;
report.dense_reference_max_abs_difference_n=denseDifference;
report.status='fail';
if all(scaledChanges<=tolerance) && all(arrayDifference<=tolerance) ...
        && referenceDifference<=tolerance && denseDifference<=tolerance
    report.status='pass';
end
fid=fopen(fullfile(secondDir,'reproducibility.json'),'w','n','UTF-8');
assert(fid>=0);cleanup=onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',jsonencode(report,'PrettyPrint',true));
assert(strcmp(report.status,'pass'),'exp01:ReproductionFailed','Reproducibility check failed.');
fprintf('REPRODUCIBILITY %s; max scaled metric difference %.12g\n',report.status,max(scaledChanges));
end
