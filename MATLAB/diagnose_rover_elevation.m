function [data, phases, bins] = diagnose_rover_elevation(data, phase, span, outputDir)
%DIAGNOSE_ROVER_ELEVATION Separate endpoint tangent bias from cable motion.

anchor = data{:, ["anchor_mount_x_m","anchor_mount_y_m","anchor_mount_z_m", ...
    "anchor_mount_qx","anchor_mount_qy","anchor_mount_qz","anchor_mount_qw"]};
rover = data{:, ["rover_mount_x_m","rover_mount_y_m","rover_mount_z_m", ...
    "rover_mount_qx","rover_mount_qy","rover_mount_qz","rover_mount_qw"]};
chords = nan(height(data), 2);
for k = 1:height(data)
    [~, ~, ~, ~, chord] = rover_tether_reference(anchor(k,1:3), rover(k,1:3), ...
        data.tether_length_m(k), anchor(k,4:7), rover(k,4:7), span);
    chords(k,:) = chord([2 4]);
end

data.phase = phase;
endpoints = ["anchor", "rover"];
symbols = ["\beta_a", "\beta_r"];
labels = unique(phase, 'stable');
edges = 0:10:90;
phaseRows = cell(0,10);
binRows = cell(0,9);
settled = startsWith(phase, "settled_") | phase == "final_hold";
fig = figure('Visible', 'off', 'Color', 'white', 'Position', [100 100 1100 440], ...
    'Name', 'Elevation residual vs. theoretical elevation', 'NumberTitle', 'off');
layout = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact');
for k = 1:2
    channel = endpoints(k) + "_el";
    theory = data.(channel + "_theory_deg");
    tangentErr = data.(channel + "_theory_error_deg");
    chordErr = data.(channel + "_deg") - chords(:,k);
    data.(channel + "_chord_deg") = chords(:,k);
    data.(channel + "_chord_error_deg") = chordErr;
    for label = labels'
        use = phase == label & isfinite(tangentErr);
        if any(use)
            times = data.sim_s(use);
            [peak, i] = max(abs(tangentErr(use)));
            phaseRows(end+1,:) = {endpoints(k), label, nnz(use), min(theory(use)), ...
                max(theory(use)), mean(tangentErr(use)), rms_error(tangentErr(use)), ...
                rms_error(chordErr(use)), peak, times(i)}; %#ok<AGROW>
        end
    end
    for subset = ["all", "settled"]
        for b = 1:numel(edges)-1
            use = abs(theory) >= edges(b) & abs(theory) < edges(b+1) & isfinite(tangentErr);
            if b == numel(edges)-1
                use = use | (abs(theory) == 90 & isfinite(tangentErr));
            end
            if subset == "settled"
                use = use & settled;
            end
            if any(use)
                binRows(end+1,:) = {endpoints(k), subset, edges(b), edges(b+1), ...
                    nnz(use), mean(tangentErr(use)), rms_error(tangentErr(use)), ...
                    rms_error(chordErr(use)), max(abs(tangentErr(use)))}; %#ok<AGROW>
            end
        end
    end

    ax = nexttile(layout);
    scatter(ax, theory(~settled), tangentErr(~settled), 9, [0.59 0.63 0.69], 'filled');
    hold(ax, 'on');
    scatter(ax, theory(settled), tangentErr(settled), 10, [0.12 0.35 0.68], 'filled');
    scatter(ax, theory(settled), chordErr(settled), 10, [0.77 0.31 0.11], 'filled');
    yline(ax, 0, ':', 'HandleVisibility', 'off');
    grid(ax, 'on');
    xlabel(ax, "$" + symbols(k) + "^{\mathrm{theory}}$ (deg)", 'Interpreter', 'latex');
    ylabel(ax, "$\Delta " + symbols(k) + "$ (deg)", 'Interpreter', 'latex');
    if k == 1
        legend(ax, 'Transient vs. tangent', 'Settled vs. tangent', ...
            'Settled vs. catenary chord', 'Location', 'best');
    end
end
phases = cell2table(phaseRows, 'VariableNames', {'endpoint','phase','samples', ...
    'theory_min_deg','theory_max_deg','bias_deg','tangent_rms_deg','chord_rms_deg', ...
    'tangent_max_abs_deg','peak_time_s'});
bins = cell2table(binRows, 'VariableNames', {'endpoint','subset','abs_theory_min_deg', ...
    'abs_theory_max_deg','samples','bias_deg','tangent_rms_deg','chord_rms_deg','tangent_max_abs_deg'});
writetable(data, fullfile(outputDir, "elevation_comparison.csv"));
writetable(phases, fullfile(outputDir, "elevation_by_phase.csv"));
writetable(bins, fullfile(outputDir, "elevation_by_angle.csv"));
exportgraphics(fig, fullfile(outputDir, "elevation_error_vs_angle.png"), 'Resolution', 160);
if usejava('desktop')
    fig.Visible = 'on';
else
    close(fig);
end
end

function value = rms_error(errors)
value = sqrt(mean(errors.^2, 'omitnan'));
end
