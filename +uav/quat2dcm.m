function R = quat2dcm(e)
%QUAT2DCM Rotation matrix from body frame to NED frame for quaternion e.
%   R = uav.quat2dcm(e) returns R such that v_ned = R * v_body.
%   e = [e0; ex; ey; ez] (scalar first). Named quat2dcm to mirror the
%   Aerospace Toolbox function, but needs no toolbox.

e0 = e(1); ex = e(2); ey = e(3); ez = e(4);
R = [ex^2+e0^2-ey^2-ez^2,  2*(ex*ey - ez*e0),     2*(ex*ez + ey*e0);
     2*(ex*ey + ez*e0),     ey^2+e0^2-ex^2-ez^2,   2*(ey*ez - ex*e0);
     2*(ex*ez - ey*e0),     2*(ey*ez + ex*e0),     ez^2+e0^2-ex^2-ey^2];
end
