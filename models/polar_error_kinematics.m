function varargout = polar_error_kinematics(arg1, varargin)
%POLAR_ERROR_KINEMATICS Rotation-invariant 5D polar error ODE & conversions.
%
% 1) Polar error ODE right-hand side (CCW circular skidpad of radius R_star):
%      derr = polar_error_kinematics(err, x3, dx3, R_star)
%    where:
%      err    = [e_r; e_chi]     radial error rho - R_star [m], course error [rad]
%      x3     = [vx; vy; r]      body velocities [m/s] and yaw rate [rad/s]
%      dx3    = [dvx; dvy; dr]   body accelerations from vehicle_dynamics()
%      R_star                    target skidpad radius [m] (> 0)
%    Equations (exact, no small-angle approximation):
%      V     = sqrt(vx^2 + vy^2)
%      dbeta = (vx*dvy - vy*dvx) / (vx^2 + vy^2)
%      de_r   = -V * sin(e_chi)
%      de_chi = r + dbeta - V * cos(e_chi) / (R_star + e_r)
%
% 2) Global pose to polar error conversion:
%      [e_r, e_chi, aux] = polar_error_kinematics('global_to_polar', pose, x3, R_star, center)
%    where pose = [X; Y; psi] (or Nx3 matrix), x3 = [vx; vy; r] (or Nx3 / Nx2 [vx, vy]),
%    center = [Xc; Yc] (optional, default [0; 0]).
%
% 3) Polar error to global pose conversion:
%      [pose, aux] = polar_error_kinematics('polar_to_global', err, x3, R_star, theta, center)
%    where err = [e_r; e_chi], x3 = [vx; vy; ...], theta = polar angle [rad]
%    (optional, default 0), center = [Xc; Yc] (optional, default [0; 0]).
%
% 4) Function handle struct for direct access:
%      h = polar_error_kinematics('helpers')
%    returns struct with fields .ode, .global_to_polar, .polar_to_global, .wrap_angle.

if ischar(arg1) || isstring(arg1)
    mode = lower(char(arg1));
    switch mode
        case 'global_to_polar'
            [varargout{1:max(nargout, 1)}] = global_to_polar(varargin{:});
        case 'polar_to_global'
            [varargout{1:max(nargout, 1)}] = polar_to_global(varargin{:});
        case 'wrap_angle'
            varargout{1} = wrap_angle(varargin{1});
        case 'helpers'
            varargout{1} = struct( ...
                'ode', @polar_ode, ...
                'global_to_polar', @global_to_polar, ...
                'polar_to_global', @polar_to_global, ...
                'wrap_angle', @wrap_angle);
        otherwise
            error('polar_error_kinematics:UnknownMode', ...
                'Unknown mode "%s". Expected global_to_polar, polar_to_global, wrap_angle, or helpers.', mode);
    end
    return
end

% Default numeric invocation: ODE right-hand side
derr = polar_ode(arg1, varargin{:});
varargout{1} = derr;
end

function derr = polar_ode(err, x3, dx3, R_star)
e_r   = err(1);
e_chi = err(2);

vx = x3(1);
vy = x3(2);
r  = x3(3);

dvx = dx3(1);
dvy = dx3(2);

V2 = vx * vx + vy * vy;
V  = sqrt(V2);
if V2 > 1e-12
    dbeta = (vx * dvy - vy * dvx) / V2;
else
    dbeta = 0.0;
end

rho = R_star + e_r;
if abs(rho) < 1e-6
    error('polar_error_kinematics:SingularRadius', ...
        'Radial distance rho = R_star + e_r is singular (|rho| < 1e-6 m).');
end

de_r   = -V * sin(e_chi);
de_chi =  r + dbeta - (V * cos(e_chi)) / rho;

derr = [de_r; de_chi];
end

function [e_r, e_chi, aux] = global_to_polar(pose, x3, R_star, center)
if nargin < 4 || isempty(center)
    Xc = 0.0;
    Yc = 0.0;
else
    Xc = center(1);
    Yc = center(2);
end

if isvector(pose)
    X   = pose(1);
    Y   = pose(2);
    psi = pose(3);
    vx  = x3(1);
    vy  = x3(2);
else
    X   = pose(:, 1);
    Y   = pose(:, 2);
    psi = pose(:, 3);
    vx  = x3(:, 1);
    vy  = x3(:, 2);
end

dx_c = X - Xc;
dy_c = Y - Yc;
rho = hypot(dx_c, dy_c);
theta = atan2(dy_c, dx_c);
e_r = rho - R_star;

beta = atan2(vy, vx);
chi = psi + beta;
chi_tan = theta + 0.5 * pi;
e_chi = wrap_angle(chi - chi_tan);

if nargout >= 3
    aux = struct('rho', rho, 'theta', theta, 'beta', beta, ...
        'chi', chi, 'chi_tan', chi_tan);
end
end

function [pose, aux] = polar_to_global(err, x3, R_star, theta, center)
if nargin < 4 || isempty(theta)
    theta = 0.0;
end
if nargin < 5 || isempty(center)
    Xc = 0.0;
    Yc = 0.0;
else
    Xc = center(1);
    Yc = center(2);
end

e_r   = err(1);
e_chi = err(2);
vx    = x3(1);
vy    = x3(2);

rho = R_star + e_r;
assert(rho > 0.0, 'polar_error_kinematics:NonPositiveRadius', ...
    'R_star + e_r must be strictly positive.');

X = Xc + rho * cos(theta);
Y = Yc + rho * sin(theta);
beta = atan2(vy, vx);
chi_tan = theta + 0.5 * pi;
psi = wrap_angle(chi_tan + e_chi - beta);

pose = [X; Y; psi];
if nargout >= 2
    aux = struct('rho', rho, 'theta', theta, 'beta', beta, 'chi_tan', chi_tan);
end
end

function a = wrap_angle(angle)
a = atan2(sin(angle), cos(angle));
end
