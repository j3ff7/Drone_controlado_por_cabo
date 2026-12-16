function plot_rover_orbit_tracking(csvPath, outputFile, radius, showPlot)
%PLOT_ROVER_ORBIT_TRACKING Compare the recorded path and heading with their targets.
arguments
    csvPath (1,1) string
    outputFile (1,1) string = "docs/rover_tether_validation/figures/asymmetric_orbit.pdf"
    radius (1,1) double {mustBePositive} = 2.30
    showPlot (1,1) logical = false
end

data = readtable(csvPath);
theta = linspace(0, 2*pi, 721);
fig = figure('Visible', 'off', 'Color', 'white', 'Position', [100 100 980 485]);
layout = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ax = nexttile(layout, 1, [2 1]);
plot(ax, data.x_m, data.y_m, 'Color', [0.12 0.35 0.68], 'LineWidth', 1.5);
hold(ax, 'on');
plot(ax, radius*cos(theta), radius*sin(theta), '--', ...
    'Color', [0.82 0.34 0.08], 'LineWidth', 1);
plot(ax, 0, 0, 'ko', 'MarkerFaceColor', 'k');
plot(ax, data.x_m(1), data.y_m(1), 's', 'Color', [0.2 0.47 0.25], ...
    'MarkerFaceColor', [0.2 0.47 0.25]);
axis(ax, 'equal');
grid(ax, 'on');
title(ax, 'Horizontal orbit');
xlabel(ax, 'World x (m)');
ylabel(ax, 'World y (m)');
legend(ax, 'Measured', 'Reference', 'Anchor', 'Start', 'Location', 'southeast');

ax = nexttile(layout, 2);
plot(ax, data.sim_s, 1e3*data.radius_error_m, 'Color', [0.12 0.35 0.68]);
yline(ax, 0, ':');
grid(ax, 'on');
title(ax, 'Radial tracking');
ylabel(ax, 'Radius error (mm)');

ax = nexttile(layout, 4);
if ismember('yaw_error_deg', data.Properties.VariableNames)
    errorDeg = data.yaw_error_deg;
else
    errorDeg = data.yaw_deg;
end
plot(ax, data.sim_s, 1e3*errorDeg, 'Color', [0.12 0.35 0.68]);
yline(ax, 0, ':');
grid(ax, 'on');
title(ax, 'Heading relative to the reference');
ylabel(ax, 'Heading error (mdeg)');
xlabel(ax, 'Simulated time (s)');
exportgraphics(fig, outputFile, 'ContentType', 'vector');
if showPlot
    fig.Visible = 'on';
else
    close(fig);
end
end
