function ax = panel(fig, rows, cols, k, rightPad)
%PANEL Axes k (row-major) of a rows x cols grid with fixed pixel margins.
%   ax = viz.panel(fig, rows, cols, k) replaces subplot so that every figure
%   keeps a band at the top for its title and identical spacing between
%   panels, whatever the figure size. rightPad (pixels, default 0) leaves
%   room for a colour bar on the right.

if nargin < 5, rightPad = 0; end
p = get(fig, 'Position');  W = p(3);  H = p(4);
left = 85/W;   right = (35 + rightPad)/W;
bottom = 62/H; top = 92/H;
hgap = 92/W;   vgap = 92/H;

w = (1 - left - right - (cols - 1)*hgap) / cols;
h = (1 - bottom - top - (rows - 1)*vgap) / rows;
r = ceil(k / cols);
c = k - (r - 1)*cols;
x = left + (c - 1)*(w + hgap);
y = 1 - top - r*h - (r - 1)*vgap;

ax = axes('Parent', fig, 'Position', [x y w h]);
hold(ax, 'on');  box(ax, 'on');  grid(ax, 'on');
end
