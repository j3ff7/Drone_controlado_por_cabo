function plot_rover_tether_validation(symmetricCsv, asymmetricCsv, reportDir)
%PLOT_ROVER_TETHER_VALIDATION Export analyses and report graphics for both cases.

arguments
    symmetricCsv (1,1) string
    asymmetricCsv (1,1) string
    reportDir (1,1) string = "docs/rover_tether_validation/figures"
end

cases = ["symmetric", "asymmetric"];
files = [symmetricCsv, asymmetricCsv];
color = [0.12 0.35 0.68; 0.80 0.25 0.12];
if ~isfolder(reportDir)
    mkdir(reportDir);
end

fig = figure('Visible', 'off', 'Color', 'white', 'Position', [100 100 800 380]);
ax = axes(fig);
hold(ax, 'on');
for k = 1:2
    [data, ~] = evaluate_rover_tether(files(k), ...
        fullfile(fileparts(files(k)), "matlab"), false);
    plot_case(data, cases(k), reportDir);

    [~, row] = min(abs(data.sim_s - 7));
    anchor = data{row, {'anchor_mount_x_m','anchor_mount_y_m','anchor_mount_z_m'}};
    rover = data{row, {'rover_mount_x_m','rover_mount_y_m','rover_mount_z_m'}};
    [~, ~, status, profile] = rover_tether_reference( ...
        anchor, rover, data.tether_length_m(row), [0 0 0 1], [0 0 0 1]);
    assert(status == "valid", "Expected free-hanging geometry at the static sample.");
    plot(ax, profile(:,1), profile(:,2), 'LineWidth', 2, 'Color', color(k,:), ...
        'DisplayName', cases(k));
    plot(ax, profile([1 end],1), profile([1 end],2), 'o', ...
        'Color', color(k,:), 'MarkerFaceColor', color(k,:), 'HandleVisibility', 'off');
end
yline(ax, 0, ':', 'Floor', 'HandleVisibility', 'off');
grid(ax, 'on');
axis(ax, 'equal');
xlabel(ax, 'Horizontal distance from anchor (m)');
ylabel(ax, 'Height above floor (m)');
legend(ax, 'Location', 'northwest');
exportgraphics(ax, fullfile(reportDir, "profiles.pdf"), 'ContentType', 'vector');
close(fig);
end

function plot_case(data, name, reportDir)
fig = figure('Visible', 'off', 'Color', 'white', 'Position', [100 100 950 640]);
layout = tiledlayout(fig, 4, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
channels = ["anchor_az", "anchor_el", "rover_az", "rover_el"];
symbols = ["\alpha_a", "\beta_a", "\alpha_r", "\beta_r"];
for k = 1:4
    observed = data{:, channels(k) + "_deg"};
    predicted = data{:, channels(k) + "_theory_deg"};
    residual = data{:, channels(k) + "_theory_error_deg"};
    if mod(k,2) == 1
        predicted = rad2deg(unwrap(deg2rad(predicted)));
        observed = predicted + residual;
    end
    nexttile(layout);
    plot(data.sim_s, observed, 'Color', [0.12 0.35 0.68]);
    hold on;
    plot(data.sim_s, predicted, '--', 'Color', [0.8 0.25 0.12]);
    title("$" + symbols(k) + "$", 'Interpreter', 'latex');
    ylabel('Angle (deg)');
    grid on;
    if k == 1
        legend('Virtual sensor', 'Ideal catenary', 'Location', 'best');
    end
    nexttile(layout);
    plot(data.sim_s, residual, 'Color', [0.22 0.45 0.24]);
    yline(0, ':');
    grid on;
    title("$\Delta " + symbols(k) + "$", 'Interpreter', 'latex');
    ylabel('Error (deg)');
end
xlabel(layout, 'Elapsed simulation time (s)');
exportgraphics(fig, fullfile(reportDir, name + "_angles.pdf"), 'ContentType', 'vector');
close(fig);
end
