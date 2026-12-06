function xdot = dynamicsEuler(x12, delta, P)
%DYNAMICSEULER 12-state (Euler-angle) form of the aircraft model, no wind.
%   xdot = uav.dynamicsEuler(x12, delta, P) with
%   x12 = [pn pe pd u v w phi theta psi p q r]'.
%
%   Used for trim and linearisation, where Euler angles give the familiar
%   longitudinal / lateral split. It calls the same force, moment and
%   rigid-body code as the quaternion simulator, so both share one model.

phi = x12(7); theta = x12(8);
x13 = [x12(1:6); uav.euler2quat(phi, theta, x12(9)); x12(10:12)];
f13 = uav.dynamics(x13, delta, zeros(3,1), zeros(3,1), P);

p = x12(10); q = x12(11); r = x12(12);
euler_dot = [p + (q*sin(phi) + r*cos(phi))*tan(theta);
             q*cos(phi) - r*sin(phi);
            (q*sin(phi) + r*cos(phi))/cos(theta)];

xdot = [f13(1:6); euler_dot; f13(11:13)];
end
