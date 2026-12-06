function [xdot, air] = dynamics(x, delta, windNED, gustBody, P)
%DYNAMICS Nonlinear 6-DOF aircraft model, xdot = f(x, delta, wind).
%   [xdot, air] = uav.dynamics(x, delta, windNED, gustBody, P)
%
%   x        13x1 state [pn pe pd u v w e0 ex ey ez p q r]'
%   delta    4x1 controls [de da dr dt]'
%   windNED  3x1 steady wind (NED), gustBody 3x1 turbulence (body axes)
%
%   See also uav.forcesMoments, uav.rigidBody, uav.dynamicsEuler.

[F, M, air] = uav.forcesMoments(x, delta, windNED, gustBody, P);
xdot = uav.rigidBody(x, F, M, P);
end
