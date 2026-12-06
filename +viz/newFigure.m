function fig = newFigure(w, h)
%NEWFIGURE White figure of a given pixel size with the project's plot defaults.
%   fig = viz.newFigure(w, h). Figures are hidden when
%   setappdata(0, 'uavVizVisible', 'off') has been called (batch runs).

vis = 'on';
if isappdata(0, 'uavVizVisible'), vis = getappdata(0, 'uavVizVisible'); end
fig = figure('Visible', vis, 'Color', 'w', 'Position', [40 40 w h], ...
             'PaperPositionMode', 'auto', 'InvertHardcopy', 'off');
set(fig, 'DefaultAxesFontSize', 10, 'DefaultLineLineWidth', 1.4, ...
         'DefaultAxesBox', 'on', 'DefaultAxesXGrid', 'on', 'DefaultAxesYGrid', 'on', ...
         'DefaultAxesColor', 'w', 'DefaultTextFontSize', 10);
end
