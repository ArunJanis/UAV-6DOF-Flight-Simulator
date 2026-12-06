function file = saveFigure(fig, outDir, name)
%SAVEFIGURE Write a figure to outDir/name.png at 150 dpi.
if ~exist(outDir, 'dir'), mkdir(outDir); end
file = fullfile(outDir, [name '.png']);
print(fig, file, '-dpng', '-r150');
end
