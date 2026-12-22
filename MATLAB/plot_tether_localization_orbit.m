function plot_tether_localization_orbit(captureDir, showPlots)
%PLOT_TETHER_LOCALIZATION_ORBIT Compare reconstructed positions and ideal angles.
arguments
    captureDir (1,1) string
    showPlots (1,1) logical = usejava('desktop')
end

d = readtable(fullfile(captureDir, "localization.csv"));
fig = figure('Color', 'white', 'Visible', 'off', 'Position', [100 90 1150 810]);
layout = tiledlayout(fig, 3, 2, 'TileSpacing', 'compact');
ax = nexttile(layout);
plot(ax, d.truth_x_m, d.truth_y_m, 'k', d.trig_x_m, d.trig_y_m, ...
    d.catenary_x_m, d.catenary_y_m, '--');
xlabel(ax, 'X from anchor (m)');
ylabel(ax, 'Y from anchor (m)');
legend(ax, 'Gazebo', 'Trigonometric', 'Catenary', 'Location', 'best');
axis(ax, 'equal');
grid(ax, 'on');

ax = nexttile(layout);
plot(ax, d.hover_s, d.body_z_m, 'k', d.hover_s, d.body_ref_z_m, '--');
xlabel(ax, 'Orbit time (s)');
ylabel(ax, 'World Z of vehicle (m)');
legend(ax, 'Gazebo', 'Command', 'Location', 'best');
grid(ax, 'on');

ax = nexttile(layout);
plot(ax, d.hover_s, d.trig_error_3d_m, d.hover_s, d.catenary_error_3d_m, '--');
xlabel(ax, 'Orbit time (s)');
ylabel(ax, '3D localization error (m)');
legend(ax, 'Trigonometric', 'Catenary', 'Location', 'best');
grid(ax, 'on');

ax = nexttile(layout);
plot(ax, d.hover_s, d.slack_m, d.hover_s, d.floor_clearance_lower_bound_m);
xlabel(ax, 'Orbit time (s)');
ylabel(ax, 'Distance (m)');
legend(ax, 'Geometric slack', 'Floor clearance lower bound', 'Location', 'best');
yline(ax, 0, 'k:', 'HandleVisibility', 'off');
grid(ax, 'on');

for endName = ["anchor", "drone"]
    ax = nexttile(layout);
    plot(ax, d.hover_s, d.(endName + "_el_world_deg"), ...
        d.hover_s, d.(endName + "_ideal_el_deg"), '--');
    legend(ax, 'Measured', 'Ideal from actual endpoints', 'Location', 'best');
    xlabel(ax, 'Orbit time (s)');
    ylabel(ax, endName + " elevation (deg)");
    grid(ax, 'on');
end
exportgraphics(fig, fullfile(captureDir, "localization_orbit.png"), 'Resolution', 150);
if showPlots
    fig.Visible = 'on';
else
    close(fig);
end
end
