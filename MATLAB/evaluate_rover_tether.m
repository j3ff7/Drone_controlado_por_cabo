function [comparison, summary, fig] = evaluate_rover_tether(csvPath, outputDir, drawPlots, showPlots, writeTables)
%EVALUATE_ROVER_TETHER Compare measured angles with an ideal free catenary.
% Positions and sensor-to-world quaternions (xyzw) come from synchronized TF.
% No measured angle or simulated cable-link pose is used to fit the theory.
arguments
    csvPath (1,1) string
    outputDir (1,1) string = fullfile(fileparts(csvPath), "matlab")
    drawPlots (1,1) logical = true
    showPlots (1,1) logical = usejava('desktop')
    writeTables (1,1) logical = true
end

data = readtable(csvPath);
mountFields = ["x_m", "y_m", "z_m", "qx", "qy", "qz", "qw"];
channels = ["anchor_az", "anchor_el", "rover_az", "rover_el"];
measuredNames = channels + "_deg";
required = ["sim_s", "tether_length_m", "rover_x_m", "rover_y_m", ...
    "rover_yaw_deg", measuredNames, "anchor_mount_" + mountFields, ...
    "rover_mount_" + mountFields];
missing = setdiff(required, string(data.Properties.VariableNames));
if ~isempty(missing)
    error("RoverTether:MissingColumns", "Missing columns: %s. Record a new CSV.", ...
        strjoin(missing, ", "));
end
if isempty(data) || any(~isfinite(data.sim_s)) || any(diff(data.sim_s) <= 0)
    error("RoverTether:InvalidTime", "Expected nonempty, strictly increasing simulation time.");
end

anchor = data{:, "anchor_mount_" + mountFields};
rover = data{:, "rover_mount_" + mountFields};
measured = data{:, measuredNames};
theory = nan(height(data), 4);
clearance = nan(height(data), 1);
status = strings(height(data), 1);
for k = 1:height(data)
    [theory(k,:), clearance(k), status(k)] = rover_tether_reference( ...
        anchor(k,1:3), rover(k,1:3), data.tether_length_m(k), ...
        anchor(k,4:7), rover(k,4:7));
end

residual = measured - theory;
residual(:, [1 3]) = mod(residual(:, [1 3]) + 180, 360) - 180;
comparison = [data, table(status, clearance, ...
    'VariableNames', {'theory_status', 'theory_min_centerline_height_m'}), ...
    array2table(theory, 'VariableNames', channels + "_theory_deg"), ...
    array2table(residual, 'VariableNames', channels + "_theory_error_deg")];

metrics = nan(4, 4);
for k = 1:4
    errors = residual(isfinite(residual(:,k)),k);
    metrics(k,1) = numel(errors);
    if ~isempty(errors)
        bias = mean(errors);
        if mod(k,2) == 1
            bias = atan2d(mean(sind(errors)), mean(cosd(errors)));
        end
        metrics(k,2:4) = [bias, sqrt(mean(errors.^2)), max(abs(errors))];
    end
end
summary = [table(channels', 'VariableNames', {'channel'}), ...
    array2table(metrics, 'VariableNames', {'samples','bias_deg','rms_deg','max_abs_deg'})];

if ~isfolder(outputDir)
    mkdir(outputDir);
end
if writeTables
    writetable(comparison, fullfile(outputDir, "angle_comparison.csv"));
    writetable(summary, fullfile(outputDir, "angle_metrics.csv"));
    fprintf("Catenary reference available for %d/%d samples.\n", ...
        nnz(status == "valid" | status == "taut"), height(data));
    disp(summary);
end
fig = [];
if drawPlots
    symbols = ["\alpha_a", "\beta_a", "\alpha_r", "\beta_r"];
    fig = figure('Visible', 'off', 'Color', 'white', 'Position', [100 100 1160 840], ...
        'Name', 'Rover tether: measured vs. catenary', 'NumberTitle', 'off');
    layout = tiledlayout(fig, 4, 2, 'TileSpacing', 'compact');
    timeAxes = gobjects(8,1);
    for k = 1:4
        timeAxes(2*k-1) = nexttile(layout);
        predicted = theory(:,k);
        observed = measured(:,k);
        if mod(k,2) == 1
            % Show measured and theoretical azimuth on the same unwrap branch.
            valid = isfinite(predicted);
            breaks = find(diff([false; valid; false]));
            for j = 1:2:numel(breaks)
                idx = breaks(j):breaks(j+1)-1;
                predicted(idx) = rad2deg(unwrap(deg2rad(predicted(idx))));
            end
            observed(valid) = predicted(valid) + residual(valid,k);
        end
        plot(data.sim_s, observed, 'Color', [0.1 0.32 0.65]);
        hold on;
        plot(data.sim_s, predicted, '--', 'Color', [0.82 0.34 0.08]);
        title("$" + symbols(k) + "$", 'Interpreter', 'latex');
        ylabel('Angle (deg)');
        grid on;
        expand_flat_limits([observed; predicted], 0.1);
        if k == 1
            legend('Measured', 'Ideal catenary', 'Location', 'best');
        end
        timeAxes(2*k) = nexttile(layout);
        plot(data.sim_s, residual(:,k), 'Color', [0.26 0.44 0.21]);
        yline(0, ':');
        grid on;
        title("$\Delta " + symbols(k) + "$", 'Interpreter', 'latex');
        ylabel('Error (deg)');
        expand_flat_limits([residual(:,k); 0], 0.1);
    end
    linkaxes(timeAxes, 'x');
    xlim(timeAxes(1), [data.sim_s(1), max(data.sim_s(end), data.sim_s(1) + eps)]);
    xlabel(layout, 'Elapsed simulation time (s)');
    exportgraphics(fig, fullfile(outputDir, "angle_comparison.png"), 'Resolution', 160);
    if showPlots
        fig.Visible = 'on';
    elseif nargout < 3
        close(fig);
    end
end
end

function expand_flat_limits(values, minimumSpan)
values = values(isfinite(values));
if ~isempty(values) && max(values) - min(values) < minimumSpan
    center = (min(values) + max(values)) / 2;
    ylim(center + [-1, 1] * minimumSpan / 2);
end
end
