function fig = missionPlot(out, M)
%MISSIONPLOT Closed-loop tracking of the demo mission.
%   fig = viz.missionPlot(out, M) with out from uav.simulate and M from
%   uav.missionMetrics.

C   = viz.colors();  r2d = 180/pi;  t = out.t;  dg = C.deg;
fig = viz.newFigure(1450, 920);
ax  = zeros(1, 6);

ax(1) = viz.panel(fig, 3, 2, 1);
plot(t, -out.pos(3, :), '-', 'Color', C.navy, 'LineWidth', 1.8);
plot(t, out.ref.h, '--', 'Color', C.orange, 'LineWidth', 1.6);
ylabel('Altitude [m]');  legend('Aircraft', 'Command', 'Location', 'northwest');
title(sprintf('Altitude: max error %.2f m, RMS %.2f m', M.hMax, M.hRMS), 'FontWeight', 'normal');

ax(2) = viz.panel(fig, 3, 2, 2);
plot(t, out.Va, '-', 'Color', C.navy, 'LineWidth', 1.0);
plot(t, out.ref.Va, '--', 'Color', C.orange, 'LineWidth', 1.8);
ylabel('Airspeed [m/s]');
title(sprintf('Airspeed: RMS error %.2f m/s (gusts included)', M.VaRMS), 'FontWeight', 'normal');

ax(3) = viz.panel(fig, 3, 2, 3);
plot(t, out.psi*r2d, '-', 'Color', C.navy, 'LineWidth', 1.8);
plot(t, out.ref.psi*r2d, '--', 'Color', C.orange, 'LineWidth', 1.6);
ylabel(['Heading \psi [' dg ']']);
title(sprintf('Heading: max error %.2f%s, RMS %.2f%s', M.psiMax, dg, M.psiRMS, dg), 'FontWeight', 'normal');

ax(4) = viz.panel(fig, 3, 2, 4);
plot(t, out.phi*r2d, '-', 'Color', C.navy, 'LineWidth', 1.6);
plot(t, out.ref.phi*r2d, '--', 'Color', C.orange, 'LineWidth', 1.6);
plot(t, out.beta*r2d, '-', 'Color', C.teal, 'LineWidth', 0.9);
ylabel(['Angle [' dg ']']);  legend('Bank \phi', 'Bank command', 'Sideslip \beta', 'Location', 'southwest');
title('Coordinated turns: bank follows command, sideslip stays small', 'FontWeight', 'normal');

ax(5) = viz.panel(fig, 3, 2, 5);
plot(t, out.delta(1, :)*r2d, 'Color', C.navy, 'LineWidth', 1.0);
plot(t, out.delta(2, :)*r2d, 'Color', C.orange, 'LineWidth', 1.0);
plot(t, out.delta(3, :)*r2d, 'Color', C.teal, 'LineWidth', 1.0);
ylabel(['Surface deflection [' dg ']']);  xlabel('Time [s]');
legend('Elevator', 'Aileron', 'Rudder', 'Location', 'southwest');
title(sprintf('Control surfaces (limits \\pm%.0f%s)', 30, dg), 'FontWeight', 'normal');

ax(6) = viz.panel(fig, 3, 2, 6);
plot(t, out.delta(4, :), 'Color', C.navy);
plot([t(1) t(end)], [1 1], 'k--', 'LineWidth', 1);
ylabel('Throttle [-]');  xlabel('Time [s]');  ylim([0 1.1]);
title(sprintf('Throttle: an actuator was saturated %.1f%% of the flight', 100*M.satFrac), 'FontWeight', 'normal');

set(ax, 'XLim', [t(1) t(end)]);
viz.figTitle(fig, sprintf('Closed-loop mission, %s turbulence: turn, climb, accelerate and turn, descend and slow', ...
             out.opts.turbulence));
end
