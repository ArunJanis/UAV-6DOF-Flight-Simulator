function fig = trajectoryPlot(out, every, scale)
%TRAJECTORYPLOT 3-D flight path coloured by airspeed, with aircraft attitude snapshots.
%   fig = viz.trajectoryPlot(out) with out from uav.simulate.
%   fig = viz.trajectoryPlot(out, every, scale) draws an aircraft every
%   'every' seconds (default 5), enlarged 'scale' times (default 25).
%   Axes are East-North-Up. Height is exaggerated 4x so climbs are visible;
%   the aircraft shapes are compensated so they still look true to shape.

if nargin < 2, every = 5;  end
if nargin < 3, scale = 25; end
zEx = 4;                                           % vertical exaggeration
C   = viz.colors();
fig = viz.newFigure(1300, 820);
ax  = axes('Parent', fig, 'Position', [0.05 0.05 0.83 0.84]);
hold(ax, 'on');

E = out.pos(2, :);  Nn = out.pos(1, :);  U = -out.pos(3, :);
ok   = isfinite(out.Va);
kEnd = find(ok, 1, 'last');
zFloor = floor(min(U(ok)) / 10) * 10 - 20;

% Path and ground track are drawn as thin tubes of patches rather than thick
% lines: thick 3-D lines are rendered unreliably by some OpenGL drivers.
dtLog = out.t(2) - out.t(1);
j  = 1:max(1, round(0.1/dtLog)):kEnd;
cm   = C.seq(64);
vLim = [floor(min(out.Va(ok))), ceil(max(out.Va(ok)))];
tube(ax, E(j), Nn(j), zFloor*ones(size(j)), [], C.light, 5, 0);           % ground track
tube(ax, E(j), Nn(j), U(j), out.Va(j), [], 3.5, 3.5/zEx);                  % flight path

% aircraft snapshots
[Fv, Ff] = airframe();
for k = 1:round(every/dtLog):kEnd
    e = uav.euler2quat(out.phi(k), out.theta(k), out.psi(k));
    Vned = (uav.quat2dcm(e) * (scale * Fv).').';            % body -> NED offsets
    Venu = [Vned(:, 2) + E(k), Vned(:, 1) + Nn(k), -Vned(:, 3)/zEx + U(k)];
    patch('Parent', ax, 'Vertices', Venu, 'Faces', Ff, 'FaceColor', C.navy, ...
          'EdgeColor', C.navy, 'LineWidth', 0.5);
    plot3([E(k) E(k)], [Nn(k) Nn(k)], [zFloor U(k)], ':', 'Color', C.gray, 'LineWidth', 0.8);
end
text(E(1), Nn(1), U(1) + 14, 'START', 'FontWeight', 'bold', 'FontSize', 10, 'HorizontalAlignment', 'center');
text(E(kEnd), Nn(kEnd), U(kEnd) + 14, 'END', 'FontWeight', 'bold', 'FontSize', 10, 'HorizontalAlignment', 'center');

xlabel('East [m]');  ylabel('North [m]');  zlabel('Altitude [m]');
set(ax, 'DataAspectRatio', [1 1 1/zEx]);
grid(ax, 'on');  box(ax, 'off');  view(ax, -38, 32);
zlim([zFloor, max(U(ok)) + 30]);
colormap(ax, cm);  caxis(ax, vLim);
cb = colorbar(ax);
set(ax, 'Position', [0.05 0.05 0.83 0.84]);
set(cb, 'Position', [0.915 0.22 0.015 0.5]);
ylabel(cb, 'Airspeed [m/s]');
viz.figTitle(fig, sprintf(['Flight path, %.0f s in %s turbulence (aircraft every %g s, drawn %gx size; ' ...
             'height exaggerated %dx)'], out.t(kEnd), out.opts.turbulence, every, scale, zEx));
end

% =====================================================================
function tube(ax, x, y, z, c, faceColor, wH, wV)
% Cross-shaped tube along a path: one horizontal ribbon (half-width wH) and
% one vertical ribbon (half-height wV), so it is visible from any angle.
x = x(:); y = y(:); z = z(:); n = numel(x);
dx = gradient(x);  dy = gradient(y);  L = hypot(dx, dy);  L(L == 0) = 1;
nx = -dy ./ L;  ny = dx ./ L;
F = [(1:n-1).', (2:n).', (n+2:2*n).', (n+1:2*n-1).'];
ribbons = {[x + wH*nx, y + wH*ny, z; x - wH*nx, y - wH*ny, z]};
if wV > 0, ribbons{end+1} = [x, y, z + wV; x, y, z - wV]; end
for r = 1:numel(ribbons)
    if isempty(c)
        patch('Parent', ax, 'Vertices', ribbons{r}, 'Faces', F, 'FaceColor', faceColor, 'EdgeColor', 'none');
    else
        patch('Parent', ax, 'Vertices', ribbons{r}, 'Faces', F, 'FaceVertexCData', [c(:); c(:)], ...
              'FaceColor', 'interp', 'EdgeColor', 'none', 'CDataMapping', 'scaled');
    end
end
end

function [V, F] = airframe()
% Simple Aerosonde-like outline in body axes (x fwd, y right, z down), span ~2.9 m
V = [ 0.95  0     0;      % 1 nose
     -1.05  0.06  0;      % 2 tail boom right
     -1.05 -0.06  0;      % 3 tail boom left
      0.12  1.45  0;      % 4 wing tip right, leading edge
     -0.08  1.45  0;      % 5 wing tip right, trailing edge
      0.12 -1.45  0;      % 6 wing tip left, leading edge
     -0.08 -1.45  0;      % 7 wing tip left, trailing edge
      0.18  0     0;      % 8 wing root leading edge
     -0.12  0     0;      % 9 wing root trailing edge
     -0.85  0.50  0;      % 10 tailplane right LE
     -1.02  0.50  0;      % 11 tailplane right TE
     -0.85 -0.50  0;      % 12 tailplane left LE
     -1.02 -0.50  0;      % 13 tailplane left TE
     -0.88  0     0;      % 14 tailplane root LE
     -1.05  0     0;      % 15 fin base TE
     -1.05  0    -0.38;   % 16 fin top
     -0.80  0     0];     % 17 fin base LE
F = [1 2 3 NaN;           % fuselage
     8 4 5 9;             % right wing
     8 6 7 9;             % left wing
     14 10 11 15;         % right tailplane
     14 12 13 15;         % left tailplane
     17 16 15 NaN];       % fin
end
