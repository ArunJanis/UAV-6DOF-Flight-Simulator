function figTitle(fig, str)
%FIGTITLE Bold title centred in the band that viz.panel leaves at the top.
%   Uses a hidden axes confined to that band, which renders identically in
%   MATLAB and Octave and never covers the plots.
p  = get(fig, 'Position');
bandH = 46 / p(4);
ax = axes('Parent', fig, 'Position', [0 1 - bandH 1 bandH], 'Visible', 'off', ...
          'HitTest', 'off', 'XLim', [0 1], 'YLim', [0 1]);
text(ax, 0.5, 0.5, str, 'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
     'FontWeight', 'bold', 'FontSize', 13, 'Interpreter', 'tex');
end
