function [phi, theta, psi] = quat2euler(e)
%QUAT2EULER Convert a unit quaternion [e0; ex; ey; ez] to 3-2-1 Euler angles.
%   [phi, theta, psi] = uav.quat2euler(e) accepts a 4x1 quaternion or a 4xN
%   array of quaternions (one per column) and returns row vectors.
%
%   See also uav.euler2quat.

e0 = e(1,:); ex = e(2,:); ey = e(3,:); ez = e(4,:);
phi   = atan2(2*(e0.*ex + ey.*ez), e0.^2 + ez.^2 - ex.^2 - ey.^2);
theta = asin(max(-1, min(1, 2*(e0.*ey - ex.*ez))));   % clamp guards round-off
psi   = atan2(2*(e0.*ez + ex.*ey), e0.^2 + ex.^2 - ey.^2 - ez.^2);
end
