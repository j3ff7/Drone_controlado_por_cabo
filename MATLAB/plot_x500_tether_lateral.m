function plot_x500_tether_lateral(runDir, showPlots)
%PLOT_X500_TETHER_LATERAL Plot synchronized angles, pose and axial loads.
arguments
    runDir (1,1) string
    showPlots (1,1) logical = usejava('desktop')
end
motion = readtable(fullfile(runDir, "measurements.csv"));
assert(height(motion) >= 2, "Not enough X500 pose samples in %s.", runDir);
phaseFile = fullfile(runDir, "phases.json");
phases = [];
if isfile(phaseFile)
    flight = jsondecode(fileread(phaseFile));
    phases = flight.phases;
end

fig = figure('Visible', 'off', 'Color', 'white', 'Position', [100 100 1150 830]);
tiles = tiledlayout(fig, 4, 2, 'TileSpacing', 'compact');
[~, runName] = fileparts(runDir);
title(tiles, "X500 tether: " + runName, 'Interpreter', 'none');
ends = ["drone", "anchor"];
subscripts = ["d", "a"];
axesList = gobjects(1, 8);

for k = 1:2
    endName = ends(k);
    for row = 1:2
        channel = "az";
        symbol = "\alpha";
        if row == 2
            channel = "el";
            symbol = "\beta";
        end
        tile = 2 * (row - 1) + k;
        ax = nexttile(tiles, tile);
        axesList(tile) = ax;
        measured = motion.(endName + "_" + channel + "_deg");
        reference = motion.(endName + "_ref_" + channel + "_deg");
        if row == 1
            offset = unwrap_finite_deg(reference) - reference;
            err = mod(measured - reference + 180, 360) - 180;
            reference = reference + offset;
            measured = reference + err;
        end
        lines = plot(ax, motion.sim_s, measured, motion.sim_s, reference, '--');
        ylabel(ax, "$" + symbol + "_{" + subscripts(k) + "}$ (deg)", 'Interpreter', 'latex');
        if row == 1
            title(ax, endName + " sensor");
            legend(ax, lines, 'Measured', 'Terminal link reference', 'Location', 'best');
        end
        grid(ax, 'on');
    end
    ax = nexttile(tiles, 4 + k);
    axesList(4 + k) = ax;
    forceFile = fullfile(runDir, endName + "_tension.csv");
    if isfile(forceFile)
        wrench = readtable(forceFile);
        if height(wrench) > 0
            h = plot(ax, wrench.sim_s, wrench.axial_n, ...
                wrench.sim_s, wrench.force_norm_n, ':');
            legend(ax, h, 'Axial (signed)', 'Force magnitude', 'Location', 'best');
        else
            title(ax, 'No matched wrench samples');
        end
    else
        title(ax, 'Wrench not recorded');
    end
    ylabel(ax, "Force at " + endName + " (N)");
    grid(ax, 'on');
end

ax = nexttile(tiles, 7);
axesList(7) = ax;
isOrbit = ~isempty(phases) && isfield(phases, "radius_reference_m");
if isOrbit
    plot(ax, motion.sim_s, motion.z_m, 'DisplayName', 'Measured');
    hold(ax, 'on');
    for k = 1:numel(phases)
        t = ([phases(k).start_ns, phases(k).end_ns] - motion.sim_time_ns(1)) * 1e-9;
        plot(ax, t, repmat(phases(k).altitude_reference_m, 1, 2), 'k--', ...
            'HandleVisibility', 'off');
    end
    ylabel(ax, 'World altitude (m)');
else
    h = plot(ax, motion.sim_s, motion.y_m, motion.sim_s, motion.z_m);
    legend(ax, h, 'Y', 'Z', 'Location', 'best');
    ylabel(ax, 'World position (m)');
end
ax = nexttile(tiles, 8);
axesList(8) = ax;
plot(ax, motion.sim_s, unwrap_finite_deg(motion.yaw_deg));
ylabel(ax, 'World yaw (deg)');
xlabel(axesList(7), 'Simulation time (s)');
xlabel(axesList(8), 'Simulation time (s)');

labels = ["Center", "+Y", "-Y", "Return"];
if isOrbit
    labels = ["CCW (high)", "CW (low)"];
end
for ax = axesList
    grid(ax, 'on');
    for k = 1:numel(phases)
        begin = (phases(k).start_ns - motion.sim_time_ns(1)) * 1e-9;
        finish = (phases(k).end_ns - motion.sim_time_ns(1)) * 1e-9;
        mark = xline(ax, begin, ':', 'HandleVisibility', 'off');
        if ax == axesList(7) && k <= numel(labels)
            mark.Label = labels(k);
        end
        xline(ax, finish, ':', 'HandleVisibility', 'off');
    end
end
linkaxes(axesList, 'x');
name = "x500_tether_lateral.png";
if isOrbit
    name = "x500_tether_orbit_signals.png";
    plot_orbit_path(runDir, motion, phases, showPlots);
end
exportgraphics(fig, fullfile(runDir, name), 'Resolution', 150);
if showPlots
    fig.Visible = 'on';
else
    close(fig);
end
end

function plot_orbit_path(runDir, motion, phases, showPlots)
fig = figure('Visible', 'off', 'Color', 'white', 'Position', [120 120 900 630]);
ax = axes(fig);
hold(ax, 'on');
colors = lines(numel(phases));
labels = ["CCW (high)", "CW (low)"];
for k = 1:numel(phases)
    p = phases(k);
    t = motion.sim_time_ns;
    mask = t >= p.start_ns & t <= p.end_ns;
    theta = linspace(0, 2*pi, 300);
    cx = p.anchor_world_m(1);
    cy = p.anchor_world_m(2);
    r = p.radius_reference_m;
    plot3(ax, cx + r*cos(theta), cy + r*sin(theta), ...
        p.altitude_reference_m*ones(size(theta)), '--', ...
        'Color', colors(k,:), 'HandleVisibility', 'off');
    plot3(ax, motion.x_m(mask), motion.y_m(mask), motion.z_m(mask), ...
        'Color', colors(k,:), 'DisplayName', labels(k), 'LineWidth', 1.3);
end
anchor = phases(1).anchor_world_m;
plot3(ax, anchor(1), anchor(2), anchor(3), 'ks', 'DisplayName', 'Anchor');
xlabel(ax, 'World X (m)');
ylabel(ax, 'World Y (m)');
zlabel(ax, 'World Z (m)');
title(ax, 'X500 trajectory (dashed: reference)');
axis(ax, 'equal');
grid(ax, 'on');
view(ax, 3);
legend(ax, 'Location', 'best');
exportgraphics(fig, fullfile(runDir, "x500_tether_orbit_path.png"), 'Resolution', 150);
if showPlots
    fig.Visible = 'on';
else
    close(fig);
end
end

function y = unwrap_finite_deg(x)
y = x;
edges = diff([false; isfinite(x); false]);
starts = find(edges == 1);
stops = find(edges == -1) - 1;
for k = 1:numel(starts)
    indices = starts(k):stops(k);
    y(indices) = rad2deg(unwrap(deg2rad(x(indices))));
end
end
