function x_next = rk4_step(rhs_fun, arg2, arg3, arg4)
%RK4_STEP Classic 4th-order Runge-Kutta fixed-step integrator.
%
% Autonomous form:
%   x_next = rk4_step(rhs_fun, x, dt)          % rhs_fun(x)
%
% Non-autonomous form:
%   x_next = rk4_step(rhs_fun, t, x, dt)       % rhs_fun(t, x)

if nargin == 3
    x = arg2;
    dt = arg3;
    k1 = rhs_fun(x);
    k2 = rhs_fun(x + 0.5 * dt * k1);
    k3 = rhs_fun(x + 0.5 * dt * k2);
    k4 = rhs_fun(x + dt * k3);
    x_next = x + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
elseif nargin == 4
    t = arg2;
    x = arg3;
    dt = arg4;
    k1 = rhs_fun(t, x);
    k2 = rhs_fun(t + 0.5 * dt, x + 0.5 * dt * k1);
    k3 = rhs_fun(t + 0.5 * dt, x + 0.5 * dt * k2);
    k4 = rhs_fun(t + dt, x + dt * k3);
    x_next = x + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
else
    error('rk4_step:InvalidArgs', 'Expected 3 (rhs, x, dt) or 4 (rhs, t, x, dt) arguments.');
end
end
