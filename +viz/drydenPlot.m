function fig = drydenPlot(D)
%DRYDENPLOT Simulated gust spectra against the Dryden model.
%   fig = viz.drydenPlot(D) with D from uav.drydenValidation.

C    = viz.colors();
fig  = viz.newFigure(1400, 500);
name = {'u_g (longitudinal)', 'v_g (lateral)', 'w_g (vertical)'};
keep = D.f > 0 & D.f <= 10;
for c = 1:3
    viz.panel(fig, 1, 3, c);
    loglog(D.f(keep), D.Psim(c, keep), '-',  'Color', C.navy,   'LineWidth', 1.2);
    loglog(D.f(keep), D.Pth(c, keep),  '--', 'Color', C.orange, 'LineWidth', 2.2);
    set(gca, 'XScale', 'log', 'YScale', 'log');
    xlabel('Frequency [Hz]');  ylabel('PSD [(m/s)^2/Hz]');
    title(sprintf('%s:  \\sigma %.2f m/s (spec %.2f)', name{c}, D.sigmaSim(c), D.sigma(c)), ...
          'FontWeight', 'normal', 'FontSize', 10);
    xlim([D.f(find(keep, 1)) 10]);
    if c == 1, legend('Simulated (Welch)', 'Dryden theory', 'Location', 'southwest'); end
end
viz.figTitle(fig, sprintf('Turbulence model check: %d minutes of simulated gusts vs. Dryden spectra', ...
             round(D.Tsim/60)));
end
