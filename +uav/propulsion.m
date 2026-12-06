function [T, Q, Omega] = propulsion(Va, dt, P)
%PROPULSION Thrust and torque of an electric motor driving a fixed-pitch propeller.
%   [T, Q, Omega] = uav.propulsion(Va, dt, P) returns propeller thrust T [N],
%   shaft torque Q [N m] and rotor speed Omega [rad/s] for airspeed Va [m/s]
%   and throttle dt in [0, 1].
%
%   The operating point is where motor torque equals propeller torque:
%       KQ*(i - i0) = rho*n^2*D^5*CQ(J),   i = (Vin - KV*Omega)/R,
%   with the propeller coefficients CT(J), CQ(J) fitted as quadratics in the
%   advance ratio J = 2*pi*Va/(Omega*D). Expanding gives a quadratic in Omega
%   that is solved in closed form, so no iteration is needed.

D   = P.Dprop;
Vin = P.Vmax * dt;

a = P.rho * D^5 * P.CQ0 / (2*pi)^2;
b = P.rho * D^4 * P.CQ1 * Va / (2*pi) + P.KQ * P.KV / P.Rmotor;
c = P.rho * D^3 * P.CQ2 * Va^2 - P.KQ * Vin / P.Rmotor + P.KQ * P.i0;

Omega = (-b + sqrt(max(b^2 - 4*a*c, 0))) / (2*a);
Omega = max(Omega, 1e-3);                 % keep J finite at zero throttle

J  = 2*pi*Va / (Omega * D);
CT = P.CT2*J^2 + P.CT1*J + P.CT0;
CQ = P.CQ2*J^2 + P.CQ1*J + P.CQ0;
n  = Omega / (2*pi);

T = P.rho * n^2 * D^4 * CT;
Q = P.rho * n^2 * D^5 * CQ;
end
