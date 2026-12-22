function plot_static_catenary_benchmark(runDir, showPlots)
%PLOT_STATIC_CATENARY_BENCHMARK Plot profile, force error and RTF of the sweep.
arguments
    runDir (1,1) string
    showPlots (1,1) logical = usejava('desktop')
end
runs = jsondecode(fileread(fullfile(runDir, "summary.json")));
if iscell(runs)
    runs = runs(cellfun(@(r) strcmp(r.status, 'complete'), runs));
    runs = vertcat(runs{:});
else
    runs = runs(strcmp({runs.status}, 'complete'));
end
assert(~isempty(runs), 'No complete recordings.');
counts = unique([runs.links]);
rtf = nan(numel(counts), 3);
angles = nan(numel(counts), 2);
tension = nan(numel(counts), 2);
fig = figure('Color', 'white', 'Visible', 'off', 'Position', [100 100 1100 760]);
tiles = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact');
profileAx = nexttile(tiles);
hold(profileAx, 'on');
colors = lines(numel(counts));
for k = 1:numel(counts)
    series = runs([runs.links] == counts(k));
    rtfs = [series.rtf];
    rtf(k,:) = [min(rtfs), median(rtfs), max(rtfs)];
    elevationErrors = arrayfun(@(r) ...
        reshape(r.angles_deg(:,2) - r.ideal_angles_deg(:,2), 1, 2), ...
        series, 'UniformOutput', false);
    tensionErrors = arrayfun(@(r) ...
        reshape(r.measured_tension_n - r.ideal_tension_n, 1, 2), ...
        series, 'UniformOutput', false);
    angles(k,:) = mean(vertcat(elevationErrors{:}), 1);
    tension(k,:) = mean(vertcat(tensionErrors{:}), 1);
    profile = readtable(fullfile(runDir, series(1).run, "profile.csv"));
    if k == 1
        plot(profileAx, profile.ideal_x_m, profile.ideal_z_m, 'k--', ...
            'DisplayName', "Ideal catenary (N=" + counts(k) + " endpoints)", 'LineWidth', 1.5);
    end
    plot(profileAx, profile.x_m, profile.z_m, '-', 'Color', colors(k,:), ...
        'DisplayName', "N = " + counts(k));
end
xlabel(profileAx, 'World X (m)');
ylabel(profileAx, 'World Z (m)');
legend(profileAx, 'Location', 'best');
grid(profileAx, 'on');
ax = nexttile(tiles);
errorbar(ax, counts, rtf(:,2), rtf(:,2)-rtf(:,1), rtf(:,3)-rtf(:,2), 'o-');
xlabel(ax, 'Links');
ylabel(ax, 'Real-time factor (sim / wall)');
grid(ax, 'on');
ax = nexttile(tiles);
plot(ax, counts, angles, 'o-');
ylabel(ax, 'Elevation error (deg)');
decorate(ax);
ax = nexttile(tiles);
plot(ax, counts, tension, 'o-');
ylabel(ax, 'Axial tension error (N)');
decorate(ax);
exportgraphics(fig, fullfile(runDir, "static_catenary_benchmark.png"), 'Resolution', 150);
if showPlots
    fig.Visible = 'on';
else
    close(fig);
end
end

function decorate(ax)
yline(ax, 0, 'k:', 'HandleVisibility', 'off');
xlabel(ax, 'Links');
legend(ax, 'Lower support', 'Upper support', 'Location', 'best');
grid(ax, 'on');
end
