function M = missionMetrics(out, limits)
%MISSIONMETRICS Tracking and safety metrics for one simulated flight.
%   M = uav.missionMetrics(out) uses the default pass/fail limits.
%   M = uav.missionMetrics(out, limits) with fields hMax [m], psiMax [deg],
%   phiMax [deg].
%
%   Pass/fail judges what the autopilot is responsible for: no divergence,
%   altitude and heading tracking, and bank angle. Airspeed and sideslip
%   are reported but not judged, because in turbulence they are dominated
%   by the gusts themselves (sigma_v / Va is about 5 deg of sideslip in
%   moderate turbulence). Actuator saturation is reported as a fraction of
%   flight time; brief throttle saturation while accelerating is expected.
%
%   M fields: hRMS, hMax, VaRMS, VaMax, psiRMS, psiMax, betaRMS, betaMax,
%   phiMax, satFrac, diverged, pass. Angles in degrees.

if nargin < 2
    limits = struct('hMax', 10, 'psiMax', 15, 'phiMax', 45);
end
r2d = 180/pi;
ok  = isfinite(out.Va);

eh   = -out.pos(3, ok) - out.ref.h(ok);
eV   = out.Va(ok) - out.ref.Va(ok);
epsi = uav.wrapAngle(out.psi(ok) - out.ref.psi(ok)) * r2d;

M.hRMS    = sqrt(mean(eh.^2));
M.hMax    = max(abs(eh));
M.VaRMS   = sqrt(mean(eV.^2));
M.VaMax   = max(abs(eV));
M.psiRMS  = sqrt(mean(epsi.^2));
M.psiMax  = max(abs(epsi));
M.betaRMS = sqrt(mean(out.beta(ok).^2)) * r2d;
M.betaMax = max(abs(out.beta(ok))) * r2d;
M.phiMax  = max(abs(out.phi(ok)))  * r2d;
M.satFrac = mean(out.saturated(ok));
M.diverged = out.diverged;
M.pass = ~out.diverged && M.hMax < limits.hMax && M.psiMax < limits.psiMax ...
         && M.phiMax < limits.phiMax;
end
