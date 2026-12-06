function [t, X] = simulateOpenLoop(P, x0, deltaFun, Tf, dt)
%SIMULATEOPENLOOP Fixed-step RK4 flight with a prescribed control history.
%   [t, X] = uav.simulateOpenLoop(P, x0, deltaFun, Tf, dt) integrates the
%   nonlinear model from the 13-state x0 for Tf seconds with step dt, in
%   still air. deltaFun(t) returns the 4x1 control vector, held constant
%   over each step. Returns t (1xN) and X (13xN).
%
%   Used for model validation (doublet responses, step-size convergence).

N = round(Tf / dt);
t = (0:N) * dt;
X = zeros(13, N+1);
X(:, 1) = x0;
w0 = zeros(3, 1);
x  = x0;
for k = 1:N
    d  = deltaFun(t(k));
    k1 = uav.dynamics(x,             d, w0, w0, P);
    k2 = uav.dynamics(x + 0.5*dt*k1, d, w0, w0, P);
    k3 = uav.dynamics(x + 0.5*dt*k2, d, w0, w0, P);
    k4 = uav.dynamics(x + dt*k3,     d, w0, w0, P);
    x  = x + dt/6 * (k1 + 2*k2 + 2*k3 + k4);
    x(7:10) = x(7:10) / norm(x(7:10));
    X(:, k+1) = x;
end
end
