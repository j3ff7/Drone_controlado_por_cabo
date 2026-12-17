function plot_tether_wind(runDir, showPlots)
%PLOT_TETHER_WIND Plot the cable-only wind pulse and its response.
arguments
    runDir (1,1) string
    showPlots (1,1) logical = usejava('desktop')
end
motion = readtable(fullfile(runDir, "poses.csv"));
switches = readtable(fullfile(runDir, "wind_commands.csv"));
angles = readtable(fullfile(runDir, "upper_angles.csv"));
upper = readtable(fullfile(runDir, "upper_wrench.csv"));
lower = readtable(fullfile(runDir, "lower_wrench.csv"));
summary = jsondecode(fileread(fullfile(runDir, "summary.json")));

fig = figure('Visible', 'off', 'Color', 'white', 'Position', [100 100 1000 860]);
layout = tiledlayout(fig, 4, 1, 'TileSpacing', 'compact');
plots = gobjects(4, 1);
plots(1) = nexttile(layout);
stairs([0; switches.trigger_sim_s; motion.sim_s(end)], ...
       [0; switches.seed_x_mps; switches.seed_x_mps(end)]);
ylabel('Wind command (m/s)');

plots(2) = nexttile(layout);
plot(motion.sim_s, motion.mass_x_m);
yline(0, ':');
ylabel('Mass world X (m)');

plots(3) = nexttile(layout);
plot(angles.sim_s, angles.elevation_deg, ...
    angles.sim_s, angles.chord_elevation_deg, '--');
ylabel('Elevation (deg)');
legend('Upper sensor', 'Support-to-mass line', 'Location', 'best');

plots(4) = nexttile(layout);
plot(upper.sim_s, upper.axial_n, lower.sim_s, lower.axial_n);
hold on;
yline(summary.expected_upper_n, ':', 'HandleVisibility', 'off');
yline(summary.expected_lower_n, ':', 'HandleVisibility', 'off');
legend('Upper joint', 'Proof-mass joint', 'Location', 'best');
ylabel('Axial force (N)');
xlabel('Simulation time (s)');
linkaxes(plots, 'x');
for ax = plots'
    for t = switches.trigger_sim_s'
        xline(ax, t, ':k', 'HandleVisibility', 'off');
    end
    grid(ax, 'on');
end
exportgraphics(fig, fullfile(runDir, "wind_response.png"), 'Resolution', 160);
if showPlots
    fig.Visible = 'on';
else
    close(fig);
end
end
