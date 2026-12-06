function fig = monteCarloPlot(MC)
%MONTECARLOPLOT Envelopes and pass/fail histograms from uav.monteCarlo.

C   = viz.colors();  r2d = 180/pi;  dg = C.deg;
fig = viz.newFigure(1450, 860);
ran = any(isfinite(MC.h), 2);
t   = MC.t;
idx = @(name) find(strcmp(MC.metricNames, name));
M   = MC.metricMat(ran, :);
runColor = 0.3*C.navy + 0.7*[1 1 1];

hist3 = {MC.h(ran, :),        MC.ref.h,        'Altitude [m]';
         MC.Va(ran, :),       MC.ref.Va,       'Airspeed [m/s]';
         MC.psi(ran, :)*r2d,  MC.ref.psi*r2d,  ['Heading [' dg ']']};
for k = 1:3
    viz.panel(fig, 2, 3, k);
    Y  = hist3{k, 1};
    hr = plot(t, Y.', '-', 'Color', runColor, 'LineWidth', 0.6);
    plot(t, min(Y, [], 1), '-', 'Color', C.navy, 'LineWidth', 0.9);
    he = plot(t, max(Y, [], 1), '-', 'Color', C.navy, 'LineWidth', 0.9);
    hn = plot(t, hist3{k, 2}, '--', 'Color', C.orange, 'LineWidth', 2);
    xlabel('Time [s]');  ylabel(hist3{k, 3});  xlim([t(1) t(end)]);
    if k == 1
        legend([hr(1) he hn], {'Individual runs', 'Envelope', 'Command'}, ...
               'Location', 'northwest', 'FontSize', 8);
    end
end

histSpec = {'hMax',   'Max altitude error [m]',           10;
            'psiMax', ['Max heading error [' dg ']'],     15;
            'phiMax', ['Max bank angle [' dg ']'],        45};
for k = 1:3
    viz.panel(fig, 2, 3, 3 + k);
    x   = M(:, idx(histSpec{k, 1}));
    lim = histSpec{k, 3};
    edges = linspace(0, max(lim, max(x)) * 1.05, 31);
    n = arrayfun(@(i) sum(x >= edges(i) & x < edges(i+1)), 1:numel(edges)-1);
    bar(edges(1:end-1) + diff(edges)/2, n, 1, 'FaceColor', C.navy, 'EdgeColor', 'w');
    ylim([0 max(n)*1.25]);
    plot([lim lim], [0 max(n)*1.25], '--', 'Color', C.red, 'LineWidth', 2);
    text(lim, max(n)*1.15, 'limit ', 'Color', C.red, 'FontWeight', 'bold', ...
         'HorizontalAlignment', 'right');
    xlabel(histSpec{k, 2});  ylabel('Number of runs');
    title(sprintf('mean %.1f, 95th percentile %.1f, worst %.1f', mean(x), ...
          MC.stats.(histSpec{k, 1}).p95, max(x)), 'FontWeight', 'normal', 'FontSize', 9);
    xlim([0 edges(end)]);
end
viz.figTitle(fig, sprintf(['Monte Carlo: %d flights with \\pm%d%% aerodynamic and \\pm%d%% mass/inertia ' ...
    'error, %s turbulence. Passed %d of %d, diverged %d'], MC.nRuns, ...
    round(100*MC.opts.spreadAero), round(100*MC.opts.spreadMass), MC.opts.turbulence, ...
    round(MC.passRate*MC.nRuns), MC.nRuns, MC.divergedCount));
end
