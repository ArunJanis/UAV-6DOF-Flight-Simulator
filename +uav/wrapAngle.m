function a = wrapAngle(a)
%WRAPANGLE Wrap angles to the interval [-pi, pi). Toolbox-free wrapToPi.
a = mod(a + pi, 2*pi) - pi;
end
