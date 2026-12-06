function [delta, zdot, ff] = autopilot(x13, Va, ref, z, AP, P)
%AUTOPILOT LQI control law with trim feed-forward and anti-windup.
%   [delta, zdot, ff] = uav.autopilot(x13, Va, ref, z, AP, P)
%
%   x13  aircraft state, Va measured airspeed [m/s]
%   ref  reference from uav.referenceGenerator
%   z    3x1 integrator states [int(h-h_ref); int(Va-Va_ref); int(psi-psi_ref)]
%
%   delta  4x1 saturated surface/throttle commands [de da dr dt]'
%   zdot   3x1 integrator rates (set to zero on a saturated channel:
%          conditional-integration anti-windup)
%   ff     struct with the feed-forward references (for logging)
%
%   Control law:  delta = delta_ff(Va_ref, gamma_ref) - K * [x - x_ref; z]
%   The feed-forward comes from the trim map, so the integrators only have
%   to remove model error, not hold the whole trim offset.

[phi, theta, psi] = uav.quat2euler(x13(7:10));
u = x13(4); v = x13(5); w = x13(6);
p = x13(11); q = x13(12); r = x13(13);
h = -x13(3);

% ---------------------------------------------------------------- feed-forward
TM     = AP.TM;
VaQ    = min(max(ref.Va, TM.Va(1)), TM.Va(end));
gamRef = asin(max(-1, min(1, ref.hdot / ref.Va)));
gamQ   = min(max(gamRef, TM.gamma(1)), TM.gamma(end));
alphaF = interp2(TM.Va, TM.gamma, TM.alpha, VaQ, gamQ);
deF    = interp2(TM.Va, TM.gamma, TM.de,    VaQ, gamQ);
dtF    = interp2(TM.Va, TM.gamma, TM.dt,    VaQ, gamQ);

phiRef   = atan(ref.Va * ref.psidot / P.g);           % coordinated-turn bank
thetaRef = alphaF + gamRef;
pRef = -ref.psidot * sin(thetaRef);
qRef =  ref.psidot * sin(phiRef) * cos(thetaRef);
rRef =  ref.psidot * cos(phiRef) * cos(thetaRef);

% ---------------------------------------------------------------- errors
eh   = h - ref.h;
eV   = Va - ref.Va;
epsi = uav.wrapAngle(psi - ref.psi);

xLon = [u - ref.Va*cos(alphaF); w - ref.Va*sin(alphaF); q - qRef; ...
        theta - thetaRef; eh; z(1); z(2)];
xLat = [v; p - pRef; r - rRef; phi - phiRef; epsi; z(3)];

dLon = [deF; dtF] - AP.Klon * xLon;
dLat = AP.latFF   - AP.Klat * xLat;

% ---------------------------------------------------------------- saturation
de = min(max(dLon(1), -P.deLim), P.deLim);
dt = min(max(dLon(2), P.dtLim(1)), P.dtLim(2));
da = min(max(dLat(1), -P.daLim), P.daLim);
dr = min(max(dLat(2), -P.drLim), P.drLim);
delta = [de; da; dr; dt];

satLon = (de ~= dLon(1)) || (dt ~= dLon(2));
satLat = (da ~= dLat(1)) || (dr ~= dLat(2));
zdot   = [eh * ~satLon; eV * ~satLon; epsi * ~satLat];

ff = struct('phiRef', phiRef, 'thetaRef', thetaRef, 'gammaRef', gamRef, ...
            'saturated', satLon || satLat);
end
