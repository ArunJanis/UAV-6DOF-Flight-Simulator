function [z, info] = newtonSolve(fun, z0, tol, maxIter)
%NEWTONSOLVE Damped Newton-Raphson solver for square nonlinear systems.
%   [z, info] = uav.newtonSolve(fun, z0) finds z with fun(z) = 0.
%   [z, info] = uav.newtonSolve(fun, z0, tol, maxIter) sets the residual
%   tolerance (default 1e-11) and iteration limit (default 50).
%
%   The Jacobian comes from central differences. Each Newton step is
%   shortened by backtracking until the residual norm drops (Armijo rule),
%   and a Levenberg-Marquardt step replaces it if the Jacobian is
%   ill-conditioned. Needs no Optimization Toolbox.
%
%   info.converged, info.iterations, info.residual

if nargin < 3 || isempty(tol),     tol = 1e-11; end
if nargin < 4 || isempty(maxIter), maxIter = 50; end

z = z0(:);
r = fun(z);
info.converged = false;
for k = 1:maxIter
    if norm(r) < tol
        info.converged = true;
        break
    end
    J = uav.numJacobian(fun, z);
    if rcond(J) > 1e-12
        dz = -J \ r;
    else
        mu = 1e-6 * norm(J, 'fro');
        dz = -(J.'*J + mu*eye(numel(z))) \ (J.'*r);
    end
    step = 1;
    rNew = fun(z + step*dz);
    while norm(rNew) > (1 - 1e-4*step) * norm(r) && step > 1e-8
        step = step / 2;
        rNew = fun(z + step*dz);
    end
    z = z + step*dz;
    r = rNew;
end
info.converged  = info.converged || norm(r) < tol;
info.iterations = k;
info.residual   = norm(r);
end
