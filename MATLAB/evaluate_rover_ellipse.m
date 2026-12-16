function metrics = evaluate_rover_ellipse(runDir, showPlots)
%EVALUATE_ROVER_ELLIPSE Compare pose and tether angles on the closed ellipse.
arguments
    runDir (1,1) string
    showPlots (1,1) logical = usejava('desktop')
end

outDir = fullfile(runDir, "matlab");
motion = readtable(fullfile(runDir, "motion.csv"));
contacts = readtable(fullfile(runDir, "contacts.csv"));
assert(~isempty(motion) && motion.test_complete(end) == 1, 'Ellipse did not complete.');
assert(isempty(contacts), 'Floor contact invalidates this free-catenary experiment.');
angles = evaluate_rover_tether(fullfile(runDir, "measurements.csv"), ...
    outDir, true, showPlots);

origin = double(motion.sim_time_ns(1));
traceTime = (double(motion.sim_time_ns) - origin)*1e-9;
posError = hypot(motion.x_m - motion.ref_x_m, motion.y_m - motion.ref_y_m);
yawError = motion.yaw_error_deg;
activeAngles = angles(double(angles.sim_time_ns) >= origin & ...
    double(angles.sim_time_ns) <= double(motion.sim_time_ns(end)), :);
assert(height(activeAngles) >= 2, 'Missing angle samples during the ellipse.');
channels = ["anchor_az", "anchor_el", "rover_az", "rover_el"];
residual = activeAngles{:, channels + "_theory_error_deg"};
angleRms = sqrt(mean(residual.^2, 1, 'omitnan'));
maxAngleGap = max(diff(activeAngles.sim_s));
anchorVectorError = terminal_vector_error(activeAngles, "anchor");
roverVectorError = terminal_vector_error(activeAngles, "rover");
metrics = table(height(activeAngles), height(contacts), min(activeAngles.clearance_lower_bound_m), ...
    min(motion.radius_m), max(motion.radius_m), min(motion.yaw_deg), max(motion.yaw_deg), ...
    sqrt(mean(posError.^2)), max(posError), sqrt(mean(yawError.^2)), max(abs(yawError)), ...
    sqrt(mean(anchorVectorError.^2)), sqrt(mean(roverVectorError.^2)), ...
    nnz(all(isfinite(residual), 2)), maxAngleGap, ...
    angleRms(1), angleRms(2), angleRms(3), angleRms(4), ...
    'VariableNames', {'sensor_samples', 'contact_events', 'min_clearance_estimate_m', ...
    'min_radius_m', 'max_radius_m', 'min_yaw_deg', 'max_yaw_deg', ...
    'position_rms_m', 'position_max_m', 'yaw_rms_deg', 'yaw_max_deg', ...
    'anchor_terminal_vector_rms_deg', 'rover_terminal_vector_rms_deg', 'free_reference_samples', ...
    'max_sample_gap_s', 'anchor_az_catenary_rms_deg', 'anchor_el_catenary_rms_deg', ...
    'rover_az_catenary_rms_deg', 'rover_el_catenary_rms_deg'});
writetable(metrics, fullfile(outDir, "ellipse_metrics.csv"));
disp(metrics);

fig = figure('Visible', 'off', 'Color', 'white', 'Position', [100 100 1050 620], ...
    'Name', 'Rover ellipse with independent heading', 'NumberTitle', 'off');
layout = tiledlayout(fig, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(layout, 1, [3 1]);
plot(ax, motion.x_m, motion.y_m, 'LineWidth', 1.3);
hold(ax, 'on');
plot(ax, motion.ref_x_m, motion.ref_y_m, '--');
plot(ax, 0, 0, 'k.');
axis(ax, 'equal');
grid(ax, 'on');
legend(ax, 'Measured', 'Reference', 'Anchor', 'Location', 'south');
xlabel(ax, 'World x (m)');
ylabel(ax, 'World y (m)');
timeAxes = gobjects(3, 1);
for k = 1:3
    timeAxes(k) = nexttile(layout, 2*k);
end
plot(timeAxes(1), traceTime, 1000*posError);
ylabel(timeAxes(1), 'Position error (mm)');
plot(timeAxes(2), traceTime, motion.yaw_deg, traceTime, motion.yaw_ref_deg, '--');
ylabel(timeAxes(2), 'Heading (deg)');
legend(timeAxes(2), 'Measured', 'Reference', 'Location', 'best');
plot(timeAxes(3), traceTime, yawError);
ylabel(timeAxes(3), 'Heading error (deg)');
xlabel(timeAxes(3), 'Elapsed simulation time (s)');
for ax = timeAxes'
    grid(ax, 'on');
end
linkaxes(timeAxes, 'x');
exportgraphics(fig, fullfile(outDir, "ellipse_tracking.png"), 'Resolution', 160);
if showPlots
    fig.Visible = 'on';
else
    close(fig);
end
end

function errorDeg = terminal_vector_error(data, endName)
sensorEl = data.(endName + "_el_deg");
linkEl = data.(endName + "_link_el_deg");
deltaAz = data.(endName + "_error_deg");
% Stable central angle between unit vectors, even for near-zero residuals.
h = sind((sensorEl - linkEl)/2).^2 + cosd(sensorEl).*cosd(linkEl).*sind(deltaAz/2).^2;
errorDeg = 2*asind(sqrt(min(1, max(0, h))));
end
