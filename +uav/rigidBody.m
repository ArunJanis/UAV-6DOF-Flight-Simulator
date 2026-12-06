function xdot = rigidBody(x, F, M, P)
%RIGIDBODY 6-DOF rigid-body equations of motion with quaternion attitude.
%   xdot = uav.rigidBody(x, F, M, P) returns the time derivative of the
%   13-element state [pn pe pd u v w e0 ex ey ez p q r]' for body-axis force
%   F [N] and moment M [N m] about the centre of gravity.
%
%   Translational:  v_dot = F/m - omega x v           (body axes)
%   Rotational:     omega_dot = J^-1 (M - omega x J*omega)
%   Attitude:       e_dot = 0.5 * Omega(omega) * e     (no singularities)

uvw = x(4:6);
e   = x(7:10);
w   = x(11:13);
p = w(1); q = w(2); r = w(3);

pos_dot = uav.quat2dcm(e) * uvw;

uvw_dot = F / P.m - [q*uvw(3) - r*uvw(2);
                     r*uvw(1) - p*uvw(3);
                     p*uvw(2) - q*uvw(1)];

e_dot = 0.5 * [0 -p -q -r;
               p  0  r -q;
               q -r  0  p;
               r  q -p  0] * e;

Jw    = P.J * w;
w_dot = P.Jinv * (M - [q*Jw(3) - r*Jw(2);
                       r*Jw(1) - p*Jw(3);
                       p*Jw(2) - q*Jw(1)]);

xdot = [pos_dot; uvw_dot; e_dot; w_dot];
end
