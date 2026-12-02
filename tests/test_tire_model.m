function tests = test_tire_model
%TEST_TIRE_MODEL Base-MATLAB checks; no official solver required here.
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
root = fileparts(fileparts(mfilename('fullpath')));
previous = path;
addpath(fullfile(root,'config'),fullfile(root,'models'));
testCase.TestData.cleanup = onCleanup(@() path(previous));
testCase.TestData.p = tire_parameters();
end

function testZeroSlip(testCase)
p = testCase.TestData.p;
verifyEqual(testCase,pacejka_lateral(0,p),0,'AbsTol',1e-12);
verifyEqual(testCase,combined_slip(0,0.9*p.mu*p.Fz,p),0,'AbsTol',1e-12);
end

function testSignAndOddSymmetry(testCase)
p = testCase.TestData.p;
a = linspace(1e-5,p.alpha_max,101);
verifyGreaterThan(testCase,pacejka_lateral(a,p),zeros(size(a)));
verifyEqual(testCase,pacejka_lateral(-a,p),-pacejka_lateral(a,p),'AbsTol',1e-10);
end

function testSmallAngleStiffness(testCase)
p = testCase.TestData.p;
expected = p.B*p.C*p.D;
for h = [1e-5,1e-6,1e-7]
    measured = (pacejka_lateral(h,p)-pacejka_lateral(-h,p))/(2*h);
    verifyEqual(testCase,measured,expected,'RelTol',1e-7);
end
end

function testLinearModel(testCase)
p = testCase.TestData.p;
a = linspace(-p.linear_alpha_max,p.linear_alpha_max,201);
verifyEqual(testCase,linear_tire(a,p),p.B*p.C*p.D*a,'AbsTol',64*eps*p.D);
verifyLessThanOrEqual(testCase,max(abs(linear_tire(a,p)-pacejka_lateral(a,p))), ...
    0.02*p.B*p.C*p.D*p.linear_alpha_max);
verifyTrue(testCase,throws(@() linear_tire(p.linear_alpha_max+1e-8,p)));
verifyTrue(testCase,throws(@() linear_tire(NaN,p)));
verifyEqual(testCase,linear_tire(a,p,0),zeros(size(a)));
end

function testContinuityAndBoundary(testCase)
p = testCase.TestData.p;
h = 1e-8;
a = [-0.2,-0.05,0,0.05,0.2];
verifyLessThanOrEqual(testCase,abs(pacejka_lateral(a+h,p)-pacejka_lateral(a-h,p)), ...
    4*p.B*p.C*p.D*h*ones(size(a)));
for signFx = [-1,1]
    near = combined_slip(0.1,signFx*p.mu*p.Fz*(1-1e-10),p);
    verifyLessThanOrEqual(testCase,abs(near)/p.D,2*sqrt(2*1e-10));
end
end

function testPureLimit(testCase)
p = testCase.TestData.p;
a = linspace(-p.alpha_max,p.alpha_max,601);
verifyEqual(testCase,combined_slip(a,0,p),pacejka_lateral(a,p),'AbsTol',1e-10);
end

function testIncreasingUtilization(testCase)
p = testCase.TestData.p;
a = linspace(-p.alpha_max,p.alpha_max,401)';
forces = zeros(numel(a),numel(p.utilization));
for k = 1:numel(p.utilization)
    forces(:,k) = abs(combined_slip(a,p.utilization(k)*p.mu*p.Fz,p));
end
verifyLessThanOrEqual(testCase,diff(forces,1,2),1e-10*ones(size(forces,1),size(forces,2)-1));
verifyEqual(testCase,forces(:,end),zeros(size(a)),'AbsTol',1e-10);
end

function testFrictionCircleBothDirections(testCase)
p = testCase.TestData.p;
[a,u] = ndgrid(linspace(-p.alpha_max,p.alpha_max,301),linspace(-1,1,121));
Fx = u*p.mu*p.Fz;
Fy = combined_slip(a,Fx,p);
normalized = (Fx/(p.mu*p.Fz)).^2 + (Fy/(p.mu*p.Fz)).^2;
verifyLessThanOrEqual(testCase,normalized,ones(size(normalized))*(1+128*eps));
end

function testFiniteRealAndShape(testCase)
p = testCase.TestData.p;
a = reshape(linspace(-p.alpha_max,p.alpha_max,60),[12,5]);
Fy = combined_slip(a,0.5*p.mu*p.Fz,p);
verifyTrue(testCase,isreal(Fy) && all(isfinite(Fy(:))));
verifySize(testCase,Fy,size(a));
verifyEqual(testCase,combined_slip(a,-0.5*p.mu*p.Fz,p),Fy,'AbsTol',1e-10);
end

function testZeroAndUnsupportedLoad(testCase)
p = testCase.TestData.p;
a = [-0.1,0,0.1];
verifyEqual(testCase,pacejka_lateral(a,p,0),zeros(size(a)));
verifyEqual(testCase,combined_slip(a,0,p,0),zeros(size(a)));
verifyError(testCase,@() combined_slip(a,1,p,0),'tire:LongitudinalLimit');
verifyError(testCase,@() pacejka_lateral(a,p,p.Fz+1),'tire:LoadRange');
verifyTrue(testCase,throws(@() combined_slip(a,0,p,-1)));
verifyTrue(testCase,throws(@() pacejka_lateral(a,p,-1)));
end

function testLongitudinalRejection(testCase)
p = testCase.TestData.p;
for direction = [-1,1]
    verifyError(testCase,@() combined_slip(0.1,direction*p.mu*p.Fz*(1+1e-8),p), ...
        'tire:LongitudinalLimit');
    verifyEqual(testCase,combined_slip(0.1,direction*p.mu*p.Fz,p),0,'AbsTol',1e-10);
end
end

function testInvalidAlphaAndForce(testCase)
p = testCase.TestData.p;
verifyError(testCase,@() pacejka_lateral(p.alpha_max+1e-8,p),'tire:AlphaRange');
verifyError(testCase,@() combined_slip([0,0.1],[0;0],p),'tire:InputSize');
for bad = {NaN,Inf,1i,[],"angle"}
    verifyTrue(testCase,throws(@() pacejka_lateral(bad{1},p)));
    verifyTrue(testCase,throws(@() combined_slip(0,bad{1},p)));
end
end

function testInvalidParameters(testCase)
p = testCase.TestData.p;
for field = {'B','C','D','E','Fz','alpha_max','mu'}
    q = p;
    q.(field{1}) = NaN;
    verifyTrue(testCase,throws(@() combined_slip(0,0,q)));
end
q = p; q.mu = 0;
verifyTrue(testCase,throws(@() combined_slip(0,0,q)));
q = p; q.mu = p.mu/2;
verifyError(testCase,@() combined_slip(0.1,0,q),'tire:InconsistentEnvelope');
end

function testPeakAndGridConvergence(testCase)
p = testCase.TestData.p;
[alphaPeak,negativePeak] = fminbnd(@(a)-pacejka_lateral(a,p),0,p.alpha_max);
verifyGreaterThan(testCase,alphaPeak,0);
verifyLessThan(testCase,alphaPeak,p.alpha_max);
verifyEqual(testCase,-negativePeak,p.D,'RelTol',1e-7);
coarse = max(pacejka_lateral(linspace(0,p.alpha_max,801),p));
fine = max(pacejka_lateral(linspace(0,p.alpha_max,1601),p));
verifyLessThanOrEqual(testCase,abs(fine-coarse)/p.D,1e-4);
end

function result = throws(callback)
try
    callback();
    result = false;
catch
    result = true;
end
end
