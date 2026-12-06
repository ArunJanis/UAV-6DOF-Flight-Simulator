function fig = convergencePlot(C4, D)
%CONVERGENCEPLOT Numerical verification: RK4 order and turbulence variance.
%   fig = viz.convergencePlot(C4, D) with C4 from uav.convergenceStudy and
%   D from uav.drydenValidation.

C   = viz.colors();
fig = viz.newFigure(1300, 520);

viz.panel(fig, 1, 2, 1);
loglog(C4.dt, C4.err, 'o-', 'Color', C.navy, 'MarkerFaceColor', C.navy, 'LineWidth', 1.8);
ref = C4.err(end) * (C4.dt / C4.dt(end)).^4;
loglog(C4.dt, ref, '--', 'Color', C.orange, 'LineWidth', 1.5);
set(gca, 'XScale', 'log', 'YScale', 'log');
xlim([C4.dt(end)/1.6, C4.dt(1)*1.6]);
xlabel('Time step \Deltat [s]');  ylabel('Final-state error  max|x - x_{ref}|');
legend(sprintf('RK4, fitted order %.2f', C4.order), 'Slope 4 reference', 'Location', 'northwest');
title('Integrator converges at 4th order', 'FontWeight', 'normal');

viz.panel(fig, 1, 2, 2);
cats = 1:3;  bw = 0.25;
b1 = bar(cats - bw, D.sigma,      bw, 'FaceColor', C.light,  'EdgeColor', 'none');
b2 = bar(cats,      D.sigmaExact, bw, 'FaceColor', C.navy,   'EdgeColor', 'none');
b3 = bar(cats + bw, D.sigmaSim,   bw, 'FaceColor', C.orange, 'EdgeColor', 'none');
set(gca, 'XTick', cats, 'XTickLabel', {'u_g', 'v_g', 'w_g'});
xlim([0.4 3.6]);
ylabel('Gust standard deviation [m/s]');
legend([b1 b2 b3], 'Specified (MIL-F-8785C)', 'Discrete model (Lyapunov)', ...
       sprintf('Sampled, %d min', round(D.Tsim/60)), 'Location', 'northeast', 'FontSize', 8);
ylim([0 max(D.sigma)*1.4]);
title('Turbulence filter delivers the specified intensity', 'FontWeight', 'normal');
viz.figTitle(fig, 'Numerical verification');
end
