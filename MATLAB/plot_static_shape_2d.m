function stats = plot_static_shape_2d(runDir, outFile, window, showPlots)
%PLOT_STATIC_SHAPE_2D Link joints vs exact catenary in the vertical plane (static bench).
%   STATS = PLOT_STATIC_SHAPE_2D(RUNDIR) reads samples.csv of every case in a
%   static_catenary_benchmark.py sweep (n<N>_r<k>), averages each joint position
%   over the time WINDOW (sim_s), and compares joint i with the exact catenary
%   through the two supports at the same arc length s_i = i*L/N. L = N * link
%   length from parameters.json. The figure uses repeat r1 of each N; the table
%   STATS covers every repeat.
%
%   addpath('MATLAB');
%   plot_static_shape_2d("results/static_catenary_link_sweep", ...
%       "docs/rover_tether_validation/figures/static_shape_2d.pdf")
arguments
    runDir (1,1) string
    outFile (1,1) string = fullfile(runDir, "static_shape_2d.pdf")
    window (1,2) double = [30 40]
    showPlots (1,1) logical = usejava('desktop')
end
cases = dir(fullfile(runDir, "n*_r*"));
cases = cases([cases.isdir]);
rows = {};
plotData = struct('N', {}, 'xz', {}, 'ideal', {}, 's', {}, 'err', {}, 'spread', {});
for k = 1:numel(cases)
    caseDir = fullfile(runDir, cases(k).name);
    p = jsondecode(fileread(fullfile(caseDir, "parameters.json")));
    N = p.num_links;
    L = N * p.length;
    d = readtable(fullfile(caseDir, "samples.csv"));
    d = d(d.sim_s >= window(1) & d.sim_s <= window(2), :);
    times = unique(d.sim_s);
    pos = nan(N + 1, 3, numel(times));
    for j = 1:numel(times)
        sj = d(d.sim_s == times(j), :);
        pos(sj.vertex + 1, :, j) = [sj.x_m sj.y_m sj.z_m];
    end
    meanPos = mean(pos, 3);
    s = (0:N)' * L / N;
    [ideal, ~, status] = tether_catenary_profile(meanPos(1, :), meanPos(end, :), L, s);
    assert(status == "valid", "Catenary failed for %s (%s).", cases(k).name, status);
    err = vecnorm(meanPos - ideal, 2, 2);
    % Spread of each joint around its time mean (residual oscillation).
    spread = max(vecnorm(pos - meanPos, 2, 2), [], 3);
    rows(end + 1, :) = {string(cases(k).name), N, numel(times), ...
        1e3 * sqrt(mean(err.^2)), 1e3 * max(err), 1e3 * max(spread), ...
        1e3 * (min(meanPos(:, 3)) - min(ideal(:, 3)))}; %#ok<AGROW>
    if endsWith(cases(k).name, "_r1")
        % Coordinates in the vertical plane of the supports.
        chord = meanPos(end, 1:2) - meanPos(1, 1:2);
        u = chord / norm(chord);
        h = @(P) (P(:, 1:2) - meanPos(1, 1:2)) * u';
        plotData(end + 1) = struct('N', N, 'xz', [h(meanPos) meanPos(:, 3)], ...
            'ideal', [], 's', s / L, 'err', 1e3 * err, 'spread', 1e3 * spread); %#ok<AGROW>
        sFine = linspace(0, L, 400)';
        fine = tether_catenary_profile(meanPos(1, :), meanPos(end, :), L, sFine);
        plotData(end).ideal = [h(fine) fine(:, 3)];
    end
end
stats = cell2table(rows, 'VariableNames', {'run', 'links', 'samples', 'rms_mm', ...
    'max_mm', 'oscillation_max_mm', 'sag_bottom_error_mm'});
stats = sortrows(stats, {'links', 'run'});
disp(stats);
writetable(stats, fullfile(runDir, "static_shape_2d.csv"));

[~, order] = sort([plotData.N]);
plotData = plotData(order);
markers = {'o', 's', '^'};
colors = lines(numel(plotData));
fig = figure('Color', 'white', 'Visible', 'off', 'Position', [60 60 1000 640]);
layout = tiledlayout(fig, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

ax = nexttile(layout, [1 2]); hold(ax, 'on');
plot(ax, plotData(1).ideal(:, 1), plotData(1).ideal(:, 2), 'k-', 'LineWidth', 1.2, ...
    'DisplayName', 'Exact catenary');
for k = 1:numel(plotData)
    plot(ax, plotData(k).xz(:, 1), plotData(k).xz(:, 2), markers{k}, 'Color', colors(k, :), ...
        'MarkerSize', 7 - 1.5 * (k - 1), 'LineWidth', 0.9, ...
        'DisplayName', sprintf('Simulated joints, N = %d', plotData(k).N));
end
axis(ax, 'equal'); grid(ax, 'on');
xlabel(ax, 'Horizontal distance from lower support (m)');
ylabel(ax, 'Height (m)');
legend(ax, 'Location', 'north', 'Box', 'off');
title(ax, 'Static cable in the vertical plane of the supports');

% Zoom around the lowest point, at millimetre scale.
axz = nexttile(layout); hold(axz, 'on');
[zmin, i0] = min(plotData(1).ideal(:, 2));
x0 = plotData(1).ideal(i0, 1);
plot(axz, plotData(1).ideal(:, 1), plotData(1).ideal(:, 2), 'k-', 'LineWidth', 1.2);
for k = 1:numel(plotData)
    plot(axz, plotData(k).xz(:, 1), plotData(k).xz(:, 2), markers{k}, ...
        'Color', colors(k, :), 'MarkerSize', 8 - 1.5 * (k - 1), 'LineWidth', 1);
end
xlim(axz, x0 + [-0.15 0.15]); ylim(axz, zmin + [-0.004 0.012]);
grid(axz, 'on');
xlabel(axz, 'Horizontal distance (m)'); ylabel(axz, 'Height (m)');
title(axz, 'Zoom at the lowest point (16 mm tall)');

axe = nexttile(layout, [1 3]); hold(axe, 'on');
for k = 1:numel(plotData)
    plot(axe, plotData(k).s, plotData(k).err, ['-' markers{k}], 'Color', colors(k, :), ...
        'MarkerSize', 5, 'DisplayName', sprintf('N = %d (RMS %.2f mm)', plotData(k).N, ...
        sqrt(mean(plotData(k).err.^2))));
end
grid(axe, 'on'); ylim(axe, [0 inf]);
xlabel(axe, 'Arc-length coordinate s/L (0: lower support, 1: upper support)');
ylabel(axe, 'Joint distance from catenary (mm)');
legend(axe, 'Location', 'northeast', 'Box', 'off');
title(axe, sprintf('Distance at equal arc length (time mean over %g-%g s)', window));

[folder, ~, ext] = fileparts(outFile);
if strlength(folder) > 0 && ~isfolder(folder), mkdir(folder); end
if ext == ".pdf"
    exportgraphics(fig, outFile, 'ContentType', 'vector');
else
    exportgraphics(fig, outFile, 'Resolution', 200);
end
if showPlots, fig.Visible = 'on'; else, close(fig); end
end
