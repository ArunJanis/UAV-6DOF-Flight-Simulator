function e = euler2quat(phi, theta, psi)
%EULER2QUAT Convert 3-2-1 Euler angles to a unit quaternion [e0; ex; ey; ez].
%   e = uav.euler2quat(phi, theta, psi) uses the scalar-first convention and
%   represents the rotation from the body frame to the NED inertial frame.
%
%   See also uav.quat2euler, uav.quat2dcm.

cph = cos(phi/2);   sph = sin(phi/2);
cth = cos(theta/2); sth = sin(theta/2);
cps = cos(psi/2);   sps = sin(psi/2);

e = [cps*cth*cph + sps*sth*sph;
     cps*cth*sph - sps*sth*cph;
     cps*sth*cph + sps*cth*sph;
     sps*cth*cph - cps*sth*sph];
end
