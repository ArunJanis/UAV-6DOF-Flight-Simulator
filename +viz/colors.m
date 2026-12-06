function C = colors()
%COLORS Shared colour palette and symbols so every figure looks consistent.
C.navy   = [0.122 0.227 0.373];
C.orange = [0.878 0.478 0.122];
C.teal   = [0.165 0.616 0.561];
C.red    = [0.753 0.224 0.169];
C.purple = [0.451 0.322 0.620];
C.gray   = [0.55 0.55 0.55];
C.light  = [0.82 0.84 0.87];
C.seq    = @(n) interp1([0 0.5 1], [C.teal; C.navy; C.orange], linspace(0, 1, n));

% degree sign: Octave strings are UTF-8 bytes, MATLAB strings are UTF-16
if exist('OCTAVE_VERSION', 'builtin') > 0
    C.deg = char([194 176]);
else
    C.deg = char(176);
end
end
