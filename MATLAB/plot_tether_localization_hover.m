function plot_tether_localization_hover(captureDir, showPlots)
%PLOT_TETHER_LOCALIZATION_HOVER Compare two estimates against Gazebo ground truth.
arguments
    captureDir (1,1) string
    showPlots (1,1) logical = usejava('desktop')
end

data = readtable(fullfile(captureDir, "localization.csv"));
figureHandle = figure('Color', 'white', 'Visible', 'off', ...
    'Position', [120 120 1150 730]);
layout = tiledlayout(figureHandle, 2, 2, 'TileSpacing', 'compact');
for coordinate = ["x", "y", "z"]
    ax = nexttile(layout);
    plot(ax, data.hover_s, data.("truth_" + coordinate + "_m"), 'k-', ...
        data.hover_s, data.("trig_" + coordinate + "_m"), ...
        data.hover_s, data.("catenary_" + coordinate + "_m"), '--');
    xlabel(ax, 'Hover time (s)');
    ylabel(ax, coordinate + " relative to anchor (m)");
    grid(ax, 'on');
end
legend(nexttile(layout, 1), 'Gazebo', 'Trigonometric', 'Catenary', ...
    'Location', 'best');
ax = nexttile(layout, 4);
plot(ax, data.hover_s, data.trig_error_3d_m, ...
    data.hover_s, data.catenary_error_3d_m, '--');
xlabel(ax, 'Hover time (s)');
ylabel(ax, '3D error (m)');
grid(ax, 'on');
exportgraphics(figureHandle, fullfile(captureDir, "localization_hover.png"), ...
    'Resolution', 150);
if showPlots
    figureHandle.Visible = 'on';
else
    close(figureHandle);
end
end
