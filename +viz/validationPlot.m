function fig = validationPlot(V)
%VALIDATIONPLOT Nonlinear vs linear response to elevator and aileron doublets.
%   fig = viz.validationPlot(V) with V from uav.validateLinearModel.

C   = viz.colors();  r2d = 180/pi;
fig = viz.newFigure(1450, 700);
for i = 1:size(V.channels, 1)
    name = V.channels{i, 1};  k = V.channels{i, 2};
    sc = 1;
    if ~isempty(strfind(name, 'deg')), sc = r2d; end
    viz.panel(fig, 2, 4, i);
    plot(V.t, V.nl(k, :)*sc,  '-',  'Color', C.navy,   'LineWidth', 2.0);
    plot(V.t, V.lin(k, :)*sc, '--', 'Color', C.orange, 'LineWidth', 1.6);
    ylabel(['\Delta' texName(name)]);
    if i > 4, xlabel('Time [s]'); end
    title(sprintf('NRMSE %.1f%%', 100*V.nrmse(i)), 'FontWeight', 'normal', 'FontSize', 9);
    xlim([V.t(1) V.t(end)]);
    if i == 1
        legend('Nonlinear 6-DOF', 'Linear model', 'Location', 'southeast', 'FontSize', 8);
    end
end
viz.figTitle(fig, sprintf(['Linear model check: 3%s elevator doublet (top row) and ' ...
             '4%s aileron doublet (bottom row) from 25 m/s trim'], C.deg, C.deg));
end

function s = texName(name)
s = strrep(name, 'theta', '\theta');
s = strrep(s, 'phi', '\phi');
end
