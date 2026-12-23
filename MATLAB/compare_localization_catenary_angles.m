function stats = compare_localization_catenary_angles(captureDirs, labels, cableLength, showPlots, phaseName)
%COMPARE_LOCALIZATION_CATENARY_ANGLES Measured vs. catenary tangent angles at both cable ends.
%   STATS = COMPARE_LOCALIZATION_CATENARY_ANGLES(DIRS) reads localization.csv in each
%   capture directory (written by evaluate_tether_localization.py) and computes, in
%   MATLAB and independently of the Python evaluation, the ideal catenary through the
%   true endpoints for every sample. It compares the tangent at the anchor and at the
%   drone with the virtual sensor angles.
%
%   Conventions (same as the sensors): world ENU, azimuth = atan2(y, x), elevation
%   positive DOWNWARD, each direction pointing from its end into the cable.
%   truth_[xyz]_m is the drone attachment relative to the anchor attachment.
%
%   Inputs
%     captureDirs  string array of capture directories (one figure per directory)
%     labels       legend/title labels, same size as captureDirs (default: folder names)
%     cableLength  deployed cable length in metres (default 2.40)
%     showPlots    open the figures (default: true on the desktop)
%
%   Output STATS: table with RMS errors and the agreement with the Python ideal angles.
%   Each figure is also saved as catenary_angle_comparison.png in its directory.
arguments
    captureDirs (1,:) string
    labels (1,:) string = string.empty
    cableLength (1,1) double {mustBePositive} = 2.40
    showPlots (1,1) logical = usejava('desktop')
    phaseName (1,1) string = "localization_orbit"
end
if isempty(labels)
    labels = arrayfun(@folderLabel, captureDirs);
end
assert(numel(labels) == numel(captureDirs), "Give one label per capture directory.");

rows = cell(numel(captureDirs), 1);
for k = 1:numel(captureDirs)
    d = readAngles(captureDirs(k), phaseName);
    theory = catenaryEndAngles(d.truth_x_m, d.truth_y_m, d.truth_z_m, cableLength);
    t = d.hover_s;

    meas.anchor = [d.anchor_az_world_deg, d.anchor_el_world_deg];
    meas.drone = [d.drone_az_world_deg, d.drone_el_world_deg];
    err.anchor = [wrapDeg(meas.anchor(:, 1) - theory.anchor_az), meas.anchor(:, 2) - theory.anchor_el];
    err.drone = [wrapDeg(meas.drone(:, 1) - theory.drone_az), meas.drone(:, 2) - theory.drone_el];

    % Independent check: the MATLAB catenary must reproduce the Python ideal angles.
    pyDiff = NaN;
    if ismember('anchor_ideal_az_deg',d.Properties.VariableNames)
        pyDiff = max(abs([wrapDeg(theory.anchor_az - d.anchor_ideal_az_deg), ...
            theory.anchor_el - d.anchor_ideal_el_deg, ...
            wrapDeg(theory.drone_az - d.drone_ideal_az_deg), ...
            theory.drone_el - d.drone_ideal_el_deg]), [], 'all', 'omitnan');
    end

    rows{k} = table(labels(k), height(d), ...
        rmsOmit(err.anchor(:, 1)), rmsOmit(err.anchor(:, 2)), ...
        rmsOmit(err.drone(:, 1)), rmsOmit(err.drone(:, 2)), pyDiff, ...
        'VariableNames', ["run", "samples", "anchor_az_rms_deg", "anchor_el_rms_deg", ...
        "drone_az_rms_deg", "drone_el_rms_deg", "max_diff_vs_python_deg"]);

    fig = figure('Color', 'white', 'Visible', 'off', 'Position', [80 60 1200 860], ...
        'DefaultAxesFontSize', 9, ...
        'Name', "Catenary angles: " + labels(k));
    layout = tiledlayout(fig, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(layout, "Sensor vs. ideal catenary through the true endpoints: " + labels(k), ...
        'Interpreter', 'none', 'FontSize', 11);
    ends = ["anchor", "drone"];
    for c = 1:2
        e = ends(c);
        ax = nexttile(layout, c);
        plot(ax, t, unwrapDeg(meas.(e)(:, 1)), 'k', t, unwrapDeg(theory.(e + "_az")), 'r--');
        title(ax, upper(extractBefore(e, 2)) + extractAfter(e, 1));
        ylabel(ax, "Azimuth (deg)");
        legend(ax, 'Sensor', 'Catenary', 'Location', 'best');
        grid(ax, 'on');

        ax = nexttile(layout, c + 2);
        plot(ax, t, meas.(e)(:, 2), 'k', t, theory.(e + "_el"), 'r--');
        ylabel(ax, "Elevation, down + (deg)");
        legend(ax, 'Sensor', 'Catenary', 'Location', 'best');
        grid(ax, 'on');

        ax = nexttile(layout, c + 4);
        plot(ax, t, err.(e)(:, 1), t, err.(e)(:, 2));
        yline(ax, 0, 'k:', 'HandleVisibility', 'off');
        ylabel(ax, "Sensor - catenary (deg)");
        xlabel(ax, 'Selected phase time (s)');
        legend(ax, sprintf('Azimuth (RMS %.2f)', rmsOmit(err.(e)(:, 1))), ...
            sprintf('Elevation (RMS %.2f)', rmsOmit(err.(e)(:, 2))), 'Location', 'best');
        grid(ax, 'on');
    end
    exportgraphics(fig, fullfile(captureDirs(k), "catenary_angle_comparison.png"), 'Resolution', 150);
    exportgraphics(fig, fullfile(captureDirs(k), "catenary_angle_comparison.pdf"), 'ContentType', 'vector');
    if showPlots
        fig.Visible = 'on';
    else
        close(fig);
    end
end

stats = vertcat(rows{:});
disp(stats);
end

function d = readAngles(directory, phaseName)
% Preserve the original orbit cross-check; hover angles can be read directly.
path = fullfile(directory, "localization.csv");
if phaseName == "localization_orbit" && isfile(path)
    d = readtable(path);
    if ismember('anchor_az_world_deg',d.Properties.VariableNames), return; end
end
m = readtable(fullfile(directory,"measurements.csv"));
flight = jsondecode(fileread(fullfile(directory,"phases.json")));
phase = flight.phases(strcmp({flight.phases.name},phaseName));
assert(numel(phase)==1,'Expected exactly one requested phase.');
m = m(m.sim_time_ns >= phase.start_ns & m.sim_time_ns <= phase.end_ns,:);
assert(~isempty(m),'No samples in requested phase.');
d = table((m.sim_time_ns-phase.start_ns)*1e-9,'VariableNames',{'hover_s'});
for axis = ["x","y","z"]
    d.("truth_"+axis+"_m") = m.("drone_mount_"+axis+"_m") - m.("anchor_mount_"+axis+"_m");
end
for endpoint = ["anchor","drone"]
    x=m.(endpoint+"_world_x"); y=m.(endpoint+"_world_y"); z=m.(endpoint+"_world_z");
    h=hypot(x,y); az=atan2d(y,x); az(h<1e-6)=NaN;
    d.(endpoint+"_az_world_deg")=az;
    d.(endpoint+"_el_world_deg")=atan2d(-z,h);
end
end
function out = catenaryEndAngles(dx, dy, dz, L)
%CATENARYENDANGLES End tangents of the heavy cable of length L between the anchor
%   (origin) and the drone attachment (dx, dy, dz). With h the horizontal span and
%   u = h/(2a), the catenary y = a*cosh((x - x0)/a) + c satisfies
%   sinh(u)/u = sqrt(L^2 - dz^2)/h and x0 = h/2 - a*atanh(dz/L).
n = numel(dx);
[out.anchor_az, out.anchor_el, out.drone_az, out.drone_el] = deal(nan(n, 1));
for i = 1:n
    h = hypot(dx(i), dy(i));
    if ~(h > 0) || abs(dz(i)) >= L || hypot(h, dz(i)) >= L
        continue  % vertical or taut: no finite catenary
    end
    ratio = sqrt(L^2 - dz(i)^2) / h;
    u = fzero(@(u) sinh(u) ./ u - ratio, [1e-9, 50]);
    a = h / (2 * u);
    x0 = h / 2 - a * atanh(dz(i) / L);
    slopeAnchor = sinh(-x0 / a);       % dz/dx leaving the anchor toward the drone
    slopeDrone = sinh((h - x0) / a);   % dz/dx arriving at the drone
    bearing = atan2d(dy(i), dx(i));
    out.anchor_az(i) = bearing;
    out.anchor_el(i) = -atand(slopeAnchor);          % into the cable, positive down
    out.drone_az(i) = wrapDeg(bearing + 180);
    out.drone_el(i) = atand(slopeDrone);             % back along the cable, positive down
end
end

function y = wrapDeg(x)
y = mod(x + 180, 360) - 180;
end

function y = unwrapDeg(x)
y = rad2deg(unwrap(deg2rad(x)));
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
