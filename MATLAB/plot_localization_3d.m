function stats = plot_localization_3d(captureDirs, labels, cableLength, showPlots, showTrig)
%PLOT_LOCALIZATION_3D 3D comparison of simulated and catenary-estimated drone position.
%   STATS = PLOT_LOCALIZATION_3D(DIRS) reads localization.csv (from
%   evaluate_tether_localization.py) in each capture directory. For each sample, it
%   recomputes in MATLAB, independently of Python, the catenary localization of the drone
%   attachment relative to the anchor, using only the two measured sensor directions and the
%   cable length (thesis Eqs. 4.2-4.7):
%       m0 = a_z/|a_xy| (anchor), m1 = -d_z/|d_xy| (drone), u = asinh(m),
%       lambda = L/(m1 - m0), horizontal = lambda (u1 - u0),
%       height = L (m1 + m0)/(sqrt(1 + m1^2) + sqrt(1 + m0^2)),
%   with the bearing taken from the anchor sensor. It compares this with the Gazebo truth
%   (simulator) and, optionally, the taut-cable trigonometric estimate.
%
%   The 3D view shows: true path (black), catenary estimate (blue), straight-line
%   estimate (orange, dashed), truth-to-estimate error segments, and at a few instants
%   the cable shape implied by the sensors (blue) next to the ideal catenary
%   through the true endpoints (grey). Coordinates are relative to the anchor attachment;
%   the floor plane is drawn at the anchor height below it.
%
%   Inputs
%     captureDirs  string array of capture directories (one figure each)
%     labels       titles, same size as captureDirs (default: folder names)
%     cableLength  deployed length in metres (default 2.40)
%     showPlots    open the figures (default: true on the desktop)
%     showTrig     include the trigonometric estimate (default true)
%
%   Output STATS: RMS/max errors and the agreement with the Python estimate.
%   Each figure is saved as localization_3d.png in its directory.
arguments
    captureDirs (1,:) string
    labels (1,:) string = string.empty
    cableLength (1,1) double {mustBePositive} = 2.40
    showPlots (1,1) logical = usejava('desktop')
    showTrig (1,1) logical = true
end
if isempty(labels)
    labels = arrayfun(@folderLabel, captureDirs);
end
assert(numel(labels) == numel(captureDirs), "Give one label per capture directory.");

blue = [0 0.447 0.741];
orange = [0.85 0.325 0.098];
rows = cell(numel(captureDirs), 1);
for k = 1:numel(captureDirs)
    d = readtable(fullfile(captureDirs(k), "localization.csv"));
    t = d.hover_s;
    truth = [d.truth_x_m, d.truth_y_m, d.truth_z_m];
    anchorDir = unitFromAngles(d.anchor_az_world_deg, d.anchor_el_world_deg);
    droneDir = unitFromAngles(d.drone_az_world_deg, d.drone_el_world_deg);
    [cat, scale, u0, u1] = catenaryEstimate(cableLength, anchorDir, droneDir);
    trig = -cableLength * droneDir;

    catErr = vecnorm(cat - truth, 2, 2);
    trigErr = vecnorm(trig - truth, 2, 2);
    pyDiff = max(vecnorm(cat - [d.catenary_x_m, d.catenary_y_m, d.catenary_z_m], 2, 2), ...
        [], 'omitnan');
    rows{k} = table(labels(k), height(d), sum(isfinite(catErr)), ...
        rmsOmit(catErr), max(catErr), rmsOmit(cat(:, 3) - truth(:, 3)), ...
        rmsOmit(trigErr), pyDiff, ...
        'VariableNames', ["run", "samples", "catenary_valid", "catenary_rms_3d_m", ...
        "catenary_max_3d_m", "catenary_rms_z_m", "trig_rms_3d_m", "max_diff_vs_python_m"]);

    anchorHeight = readAnchorHeight(captureDirs(k));
    fig = figure('Color', 'white', 'Visible', 'off', 'Position', [60 60 1350 760], ...
        'DefaultAxesFontSize', 9, 'Name', "Localization 3D: " + labels(k));
    layout = tiledlayout(fig, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(layout, sprintf("%s: catenary RMS %.3f m (max %.3f m), straight line RMS %.3f m", ...
        labels(k), rmsOmit(catErr), max(catErr), rmsOmit(trigErr)), ...
        'Interpreter', 'none', 'FontSize', 11);

    ax = nexttile(layout, 1, [2 2]);
    hold(ax, 'on');
    drawFloorAndPost(ax, truth, trig, showTrig, anchorHeight);
    pick = round(linspace(1, height(d), 9));
    for i = pick(1:end - 1)
        shape = idealCatenaryShape(truth(i, :), cableLength);
        plot3(ax, shape(:, 1), shape(:, 2), shape(:, 3), 'Color', [0.6 0.6 0.6], ...
            'LineWidth', 1.0, 'HandleVisibility', 'off');
        sensed = sensedCatenaryShape(anchorDir(i, :), scale(i), u0(i), u1(i));
        plot3(ax, sensed(:, 1), sensed(:, 2), sensed(:, 3), ':', 'Color', blue, ...
            'LineWidth', 1.2, 'HandleVisibility', 'off');
    end
    every = max(1, round(height(d) / 60));
    for i = 1:every:height(d)
        plot3(ax, [truth(i, 1) cat(i, 1)], [truth(i, 2) cat(i, 2)], [truth(i, 3) cat(i, 3)], ...
            'Color', [0.75 0.75 0.95], 'HandleVisibility', 'off');
    end
    plot3(ax, truth(:, 1), truth(:, 2), truth(:, 3), 'k', 'LineWidth', 2.0);
    plot3(ax, cat(:, 1), cat(:, 2), cat(:, 3), 'Color', blue, 'LineWidth', 1.4);
    if showTrig
        plot3(ax, trig(:, 1), trig(:, 2), trig(:, 3), '--', 'Color', orange, 'LineWidth', 1.2);
    end
    plot3(ax, 0, 0, 0, 'kp', 'MarkerFaceColor', 'y', 'MarkerSize', 13);
    plot3(ax, truth(1, 1), truth(1, 2), truth(1, 3), 'ko', 'MarkerFaceColor', 'g');
    entries = ["Gazebo (truth)", "Catenary from sensors"];
    if showTrig
        entries(end + 1) = "Straight line (Eq. 4.1)";
    end
    entries = [entries, "Anchor", "Start"];
    % Proxies for the cable shapes so they appear once in the legend.
    plot3(ax, nan, nan, nan, 'Color', [0.6 0.6 0.6], 'LineWidth', 1.0);
    plot3(ax, nan, nan, nan, ':', 'Color', blue, 'LineWidth', 1.2);
    entries = [entries, "Ideal catenary, true ends", "Catenary from sensors (cable)"];
    legend(ax, entries, 'Location', 'northwest', 'FontSize', 8, 'Box', 'off');
    xlabel(ax, 'X from anchor (m)');
    ylabel(ax, 'Y from anchor (m)');
    zlabel(ax, 'Z from anchor (m)');
    axis(ax, 'equal');
    grid(ax, 'on');
    view(ax, -35, 22);
    rotate3d(ax, 'on');

    ax = nexttile(layout, 3);
    plot(ax, t, catErr, 'Color', blue);
    hold(ax, 'on');
    if showTrig
        plot(ax, t, trigErr, '--', 'Color', orange);
    end
    ylabel(ax, '3D error (m)');
    ylim(ax, [0 inf]);
    xlabel(ax, 'Orbit time (s)');
    grid(ax, 'on');
    legend(ax, entries(1 + (1:1 + showTrig)), 'Location', 'northoutside', 'FontSize', 8);

    ax = nexttile(layout, 6);
    plot(ax, t, cat - truth);
    yline(ax, 0, 'k:', 'HandleVisibility', 'off');
    ylabel(ax, 'Catenary - truth (m)');
    xlabel(ax, 'Orbit time (s)');
    legend(ax, 'X', 'Y', 'Z', 'Location', 'best');
    grid(ax, 'on');

    exportgraphics(fig, fullfile(captureDirs(k), "localization_3d.png"), 'Resolution', 300);
    if showPlots
        fig.Visible = 'on';
    else
        close(fig);
    end
end
stats = vertcat(rows{:});
disp(stats);
end

function u = unitFromAngles(azDeg, elDownDeg)
% Sensor convention: azimuth atan2(y, x), elevation positive downward.
u = [cosd(elDownDeg) .* cosd(azDeg), cosd(elDownDeg) .* sind(azDeg), -sind(elDownDeg)];
end

function [p, scale, u0, u1] = catenaryEstimate(L, a, d)
a = a ./ vecnorm(a, 2, 2);
d = d ./ vecnorm(d, 2, 2);
ha = hypot(a(:, 1), a(:, 2));
hd = hypot(d(:, 1), d(:, 2));
m0 = a(:, 3) ./ ha;
m1 = -d(:, 3) ./ hd;
valid = ha > 1e-6 & hd > 1e-6 & (m1 - m0) > 1e-8;
u0 = asinh(m0);
u1 = asinh(m1);
scale = L ./ (m1 - m0);
radius = scale .* (u1 - u0);
heightEst = L * (m1 + m0) ./ (hypot(1, m1) + hypot(1, m0));
p = [radius .* a(:, 1) ./ ha, radius .* a(:, 2) ./ ha, heightEst];
p(~valid, :) = nan;
[scale(~valid), u0(~valid), u1(~valid)] = deal(nan);
end

function xyz = sensedCatenaryShape(a, scale, u0, u1)
% Cable implied by the sensors: x = lambda (u - u0), z = lambda (cosh u - cosh u0).
if ~isfinite(scale)
    xyz = nan(1, 3);
    return
end
u = linspace(u0, u1, 60)';
x = scale * (u - u0);
z = scale * (cosh(u) - cosh(u0));
bearing = atan2(a(2), a(1));
xyz = [x * cos(bearing), x * sin(bearing), z];
end

function xyz = idealCatenaryShape(endPoint, L)
% Heavy cable of length L through the anchor (origin) and the true drone attachment.
h = hypot(endPoint(1), endPoint(2));
dz = endPoint(3);
if ~(h > 0) || hypot(h, dz) >= L
    xyz = [0 0 0; endPoint];
    return
end
u = fzero(@(u) sinh(u) ./ u - sqrt(L^2 - dz^2) / h, [1e-9, 50]);
a = h / (2 * u);
x0 = h / 2 - a * atanh(dz / L);
x = linspace(0, h, 60)';
z = a * (cosh((x - x0) / a) - cosh(-x0 / a));
bearing = atan2(endPoint(2), endPoint(1));
xyz = [x * cos(bearing), x * sin(bearing), z];
end

function drawFloorAndPost(ax, truth, trig, showTrig, anchorHeight)
pts = truth;
if showTrig
    pts = [pts; trig];
end
span = max(abs(pts(:, 1:2)), [], 'all', 'omitnan') + 0.2;
[gx, gy] = meshgrid([-span span]);
surf(ax, gx, gy, -anchorHeight * ones(2), 'FaceColor', [0.85 0.9 0.85], ...
    'FaceAlpha', 0.35, 'EdgeColor', 'none', 'HandleVisibility', 'off');
plot3(ax, [0 0], [0 0], [-anchorHeight 0], 'Color', [0.4 0.3 0.2], 'LineWidth', 4, ...
    'HandleVisibility', 'off');
end

function h = readAnchorHeight(captureDir)
% Anchor attachment height above the floor, from the recorded phase (default 0.1515 m).
h = 0.1515;
path = fullfile(captureDir, "phases.json");
if isfile(path)
    phases = jsondecode(fileread(path));
    if isfield(phases, 'phases') && isfield(phases.phases(1), 'anchor_world_m')
        h = phases.phases(1).anchor_world_m(3);
    end
end
end

function r = rmsOmit(x)
r = sqrt(mean(x.^2, 'omitnan'));
end

function s = folderLabel(p)
parts = split(strip(p, 'right', '/'), '/');
s = parts(end);
if s == "capture" && numel(parts) > 2
    s = parts(end - 2);
end
end
