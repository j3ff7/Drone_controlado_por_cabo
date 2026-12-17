function plot_tension_drop(runDir, showPlots)
%PLOT_TENSION_DROP Plot proof-mass trajectory and measured axial loads.
arguments
    runDir (1,1) string
    showPlots (1,1) logical = usejava('desktop')
end
summary = jsondecode(fileread(fullfile(runDir, "summary.json")));
motion = readtable(fullfile(runDir, "poses.csv"));
upper = readtable(fullfile(runDir, "upper_wrench.csv"));
lower = readtable(fullfile(runDir, "lower_wrench.csv"));
height = summary.min_tip_height_m - min(motion.tip_z_m);
fig = figure('Visible', 'off', 'Color', 'white', 'Position', [100 100 1050 700]);
layout = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact');
ax = nexttile(layout, 1, [2 1]);
plot(ax, motion.mass_x_m, motion.mass_z_m + height);
hold(ax, 'on');
plot(ax, motion.mass_x_m(1), motion.mass_z_m(1) + height, 'ko');
plot(ax, motion.mass_x_m(end), motion.mass_z_m(end) + height, 'ks');
legend(ax, 'Trajectory', 'First sample', 'Last sample', 'Location', 'best');
axis(ax, 'equal');
grid(ax, 'on');
xlabel(ax, 'World x (m)');
ylabel(ax, 'World z (m)');

angleAx = nexttile(layout, 2);
angleFile = fullfile(runDir, "upper_angles.csv");
if isfile(angleFile)
    angles = readtable(angleFile);
    plot(angleAx, angles.sim_s, angles.elevation_deg, ...
        angles.sim_s, angles.chord_elevation_deg, '--');
    ylabel(angleAx, 'Elevation from horizontal (deg)');
    legend(angleAx, 'Upper sensor (local)', 'Support-to-mass line', 'Location', 'best');
else
    plot(angleAx, motion.sim_s, motion.swing_deg);
    ylabel(angleAx, 'Angle from downward vertical (deg)');
end
grid(angleAx, 'on');

forceAx = nexttile(layout, 4);
plot(forceAx, upper.sim_s, upper.axial_n, lower.sim_s, lower.axial_n);
hold(forceAx, 'on');
yline(forceAx, summary.expected_upper_n, ':', 'HandleVisibility', 'off');
yline(forceAx, summary.expected_lower_n, ':', 'HandleVisibility', 'off');
legend(forceAx, 'Upper joint', 'Proof-mass joint', 'Location', 'best');
xlabel(forceAx, 'Simulation time after release (s)');
ylabel(forceAx, 'Signed axial force (N)');
grid(forceAx, 'on');
linkaxes([angleAx forceAx], 'x');

exportgraphics(fig, fullfile(runDir, "drop.png"), 'Resolution', 160);
if showPlots
    fig.Visible = 'on';
else
    close(fig);
end
end
