function ref = referenceGenerator(ref, cmd, AP, dt)
%REFERENCEGENERATOR Smooth, flyable references from step commands.
%   ref = uav.referenceGenerator(ref, cmd, AP, dt) advances the reference
%   state by one time step.
%
%   ref  struct: h, hdot, Va, psi, psidot  (current reference)
%   cmd  struct: h, Va, psi                (target values, may jump)
%
%   Altitude and heading follow a rate-limited first-order capture whose
%   rate itself is smoothed, so the commanded climb angle and bank angle
%   change gradually. Airspeed is acceleration-limited. Without this,
%   a step command would demand an instant bank or pitch change that no
%   aircraft can follow and the actuators would saturate.

R = AP.ref;

% altitude
hdotTgt  = max(-R.hdotMax, min(R.hdotMax, R.kh * (cmd.h - ref.h)));
ref.hdot = ref.hdot + (hdotTgt - ref.hdot) * dt / R.tauH;
ref.h    = ref.h + ref.hdot * dt;

% heading (shortest way round); turn rate also capped by the bank limit,
% since a coordinated turn needs tan(phi) = Va * psi_dot / g
err        = uav.wrapAngle(cmd.psi - ref.psi);
rateMax    = min(R.psidotMax, 9.81 * tan(R.phiMax) / ref.Va);
rateTgt    = max(-rateMax, min(rateMax, R.kpsi * err));
ref.psidot = ref.psidot + (rateTgt - ref.psidot) * dt / R.tauPsi;
ref.psi    = uav.wrapAngle(ref.psi + ref.psidot * dt);

% airspeed
ref.Va = ref.Va + max(-R.aMax*dt, min(R.aMax*dt, cmd.Va - ref.Va));
end
