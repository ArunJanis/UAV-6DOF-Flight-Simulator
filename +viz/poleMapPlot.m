function fig = poleMapPlot(S, Vnom)
%POLEMAPPLOT How the aircraft's eigenvalues move as airspeed changes.
%   fig = viz.poleMapPlot(S, Vnom) with S from uav.poleSweep. Colour shows
%   airspeed; black circles mark the design point Vnom.

C   = viz.colors();
fig = viz.newFigure(1400, 520);
cm  = C.seq(64);
k0  = find(abs(S.Va - Vnom) < 1e-9, 1);
VaM = repmat(S.Va, 4, 1);

panels = {S.lamLon, 'Longitudinal modes',        [];
          S.lamLon, 'Phugoid (zoomed in)',       [-0.6 0.15 -0.8 0.8];
          S.lamLat, 'Lateral-directional modes', []};
ax = zeros(1, 3);
for k = 1:3
    ax(k) = viz.panel(fig, 1, 3, k, 95);
    lam = panels{k, 1};
    plot([0 0], [-100 100], '-', 'Color', C.gray, 'LineWidth', 0.8);
    plot([-100 100], [0 0], '-', 'Color', C.gray, 'LineWidth', 0.8);
    scatter(real(lam(:)), imag(lam(:)), 22, VaM(:), 'filled');
    plot(real(lam(:, k0)), imag(lam(:, k0)), 'o', 'MarkerSize', 10, ...
         'MarkerEdgeColor', 'k', 'LineWidth', 1.5);
    colormap(ax(k), cm);  caxis([S.Va(1) S.Va(end)]);
    xlabel('Real part [1/s]');  ylabel('Imaginary part [rad/s]');
    title(panels{k, 2}, 'FontWeight', 'normal');
    if ~isempty(panels{k, 3})
        axis(panels{k, 3});
    else
        r = real(lam(:));  i = imag(lam(:));
        axis([min(r)*1.1 - 0.5, max(max(r), 0)*1.1 + 1.5, min(i)*1.15 - 0.5, max(i)*1.15 + 0.5]);
    end
end

% mode labels at the design point
t0 = S.modes(k0).table;
axes(ax(1));  lbl(t0(1), 'Short period', 'left', 0.03);   lbl(t0(2), 'Phugoid', 'right', 0.04);
axes(ax(2));  lbl(t0(2), 'Phugoid', 'left', 0.03);
axes(ax(3));
spiralName = 'Spiral';
if real(t0(5).lambda(1)) > 0, spiralName = 'Spiral (unstable, slow)'; end
lbl(t0(3), 'Roll subsidence', 'center', 0.06);
lbl(t0(4), 'Dutch roll', 'right', 0.03);
lbl(t0(5), spiralName, 'right', 0.06);

p  = get(ax(3), 'Position');
cb = colorbar(ax(3));
set(ax(3), 'Position', p);
set(cb, 'Position', [p(1) + p(3) + 0.012, p(2), 0.012, p(4)]);
ylabel(cb, 'Airspeed V_a [m/s]');
viz.figTitle(fig, sprintf(['Eigenvalue migration with airspeed (%g to %g m/s); ' ...
             'circled = design point %g m/s'], S.Va(1), S.Va(end), Vnom));
end

function lbl(s, name, align, dyFrac)
l  = s.lambda(imag(s.lambda) >= 0);
l  = l(1);
yl = ylim;
if strcmp(align, 'left'),  name = ['  ' name]; end
if strcmp(align, 'right'), name = [name '  ']; end
text(real(l), imag(l) + dyFrac*diff(yl), name, 'FontSize', 9, 'FontWeight', 'bold', ...
     'HorizontalAlignment', align, 'VerticalAlignment', 'bottom');
end
