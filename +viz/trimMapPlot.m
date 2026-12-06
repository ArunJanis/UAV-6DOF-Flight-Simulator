function fig = trimMapPlot(TM)
%TRIMMAPPLOT Trim angle of attack, elevator and throttle across the flight envelope.
%   Solid lines are flyable trims; dotted segments exceed an actuator limit
%   (full throttle at high speed, full elevator at low speed) and so mark
%   the edge of the flight envelope.

C   = viz.colors();  r2d = 180/pi;
fig = viz.newFigure(1350, 500);
nG  = numel(TM.gamma);
cm  = C.seq(nG);
vars = {TM.alpha*r2d, 'Angle of attack \alpha [deg]', '\alpha is set by airspeed';
        TM.de*r2d,    'Elevator \delta_e [deg]',      'Elevator is set by airspeed too';
        TM.dt,        'Throttle \delta_t [-]',        'Climb angle is paid for in throttle'};
h = zeros(nG, 1);
for k = 1:3
    viz.panel(fig, 1, 3, k);
    for i = 1:nG
        y  = vars{k, 1}(i, :);
        yf = y;  yf(~TM.feasible(i, :)) = NaN;
        plot(TM.Va, y, ':', 'Color', cm(i, :), 'LineWidth', 1.0);
        h(i) = plot(TM.Va, yf, '-', 'Color', cm(i, :), 'LineWidth', 1.8);
    end
    if k == 3
        plot([TM.Va(1) TM.Va(end)], [1 1], 'k--', 'LineWidth', 1);
        text(TM.Va(1) + 0.5, 1.04, 'full throttle', 'FontSize', 9);
        ylim([0.2 1.2]);
    end
    xlabel('Airspeed V_a [m/s]');  ylabel(vars{k, 2});
    title(vars{k, 3}, 'FontWeight', 'normal');
    xlim([TM.Va(1) TM.Va(end)]);
end
labels = arrayfun(@(g) sprintf('\\gamma = %+d%s', round(g*r2d), C.deg), TM.gamma, 'UniformOutput', false);
legend(h, labels, 'Location', 'southeast', 'FontSize', 8);
viz.figTitle(fig, sprintf(['Trim map: %d trim points, %d flyable, largest residual %.1e ' ...
             '(dotted = outside actuator limits)'], numel(TM.dt), nnz(TM.feasible), max(TM.residual(:))));
end
