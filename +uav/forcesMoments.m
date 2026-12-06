function [F, M, air] = forcesMoments(x, delta, windNED, gustBody, P)
%FORCESMOMENTS Total external force and moment on the aircraft, in body axes.
%   [F, M, air] = uav.forcesMoments(x, delta, windNED, gustBody, P)
%
%   x        13x1 state [pn pe pd u v w e0 ex ey ez p q r]'
%   delta    4x1 controls [de da dr dt]'  (rad, rad, rad, 0..1)
%   windNED  3x1 steady wind in the NED frame [m/s]
%   gustBody 3x1 turbulence in body axes [m/s]
%   P        parameter struct from uav.aerosondeParams
%
%   F    3x1 force  [fx fy fz]' including gravity and thrust  [N]
%   M    3x1 moment [l m n]'  about the centre of gravity      [N m]
%   air  3x1 air data [Va alpha beta]'                           [m/s rad rad]
%
%   Lift uses a sigmoid blend between the linear lift curve and flat-plate
%   lift, so the model behaves sensibly past stall. Drag uses a parabolic
%   polar. Lateral forces and moments are linear in the stability derivatives.

e  = x(7:10);
p  = x(11); q = x(12); r = x(13);
e0 = e(1); ex = e(2); ey = e(3); ez = e(4);
de = delta(1); da = delta(2); dr = delta(3); dt = delta(4);

% ---------------------------------------------------------------- air data
R      = uav.quat2dcm(e);
Vrel   = x(4:6) - (R.' * windNED + gustBody);       % velocity relative to air mass
Va     = sqrt(Vrel.' * Vrel);
if Va > 1e-6
    alpha = atan2(Vrel(3), Vrel(1));
    beta  = asin(Vrel(2) / Va);
    k_lon = P.c / (2*Va);                           % non-dimensional rate scaling
    k_lat = P.b / (2*Va);
else
    alpha = 0; beta = 0; k_lon = 0; k_lat = 0;
end
air  = [Va; alpha; beta];
qbar = 0.5 * P.rho * Va^2;

% ---------------------------------------------------------------- gravity (body axes)
fg = P.m * P.g * [2*(ex*ez - ey*e0);
                  2*(ey*ez + ex*e0);
                  ez^2 + e0^2 - ex^2 - ey^2];

% ---------------------------------------------------------------- lift & drag
blendNum = 1 + exp(-P.Mstall*(alpha - P.alpha0)) + exp(P.Mstall*(alpha + P.alpha0));
blendDen = (1 + exp(-P.Mstall*(alpha - P.alpha0))) * (1 + exp(P.Mstall*(alpha + P.alpha0)));
sigma    = blendNum / blendDen;
CLlin    = P.CL0 + P.CLalpha*alpha;
CL       = (1 - sigma)*CLlin + sigma*(2*sign(alpha)*sin(alpha)^2*cos(alpha));
CD       = P.CDp + CLlin^2 / (pi * P.e * P.AR);

ca = cos(alpha); sa = sin(alpha);
Lift = qbar*P.S*(CL + P.CLq*k_lon*q + P.CLde*de);
Drag = qbar*P.S*(CD + P.CDq*k_lon*q + P.CDde*de);

% ---------------------------------------------------------------- propulsion
[T, Qp] = uav.propulsion(Va, dt, P);

% ---------------------------------------------------------------- total force
fx = -Drag*ca + Lift*sa + T;
fz = -Drag*sa - Lift*ca;
fy = qbar*P.S*(P.CY0 + P.CYbeta*beta + P.CYp*k_lat*p + P.CYr*k_lat*r ...
               + P.CYda*da + P.CYdr*dr);
F  = [fx; fy; fz] + fg;

% ---------------------------------------------------------------- total moment
l = qbar*P.S*P.b*(P.Cl0 + P.Clbeta*beta + P.Clp*k_lat*p + P.Clr*k_lat*r ...
                  + P.Clda*da + P.Cldr*dr) - Qp;     % propeller reaction torque
m = qbar*P.S*P.c*(P.Cm0 + P.Cmalpha*alpha + P.Cmq*k_lon*q + P.Cmde*de);
n = qbar*P.S*P.b*(P.Cn0 + P.Cnbeta*beta + P.Cnp*k_lat*p + P.Cnr*k_lat*r ...
                  + P.Cnda*da + P.Cndr*dr);
M = [l; m; n];
end
