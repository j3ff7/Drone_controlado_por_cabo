function [comparison, plateaus, phases, bins] = evaluate_rover_near_taut(runDir, terminalSpan)
%EVALUATE_ROVER_NEAR_TAUT Plot angles and summarize the final 3 s of each stop.

arguments
    runDir (1,1) string = "build/rover-near-taut"
    terminalSpan (1,1) double {mustBePositive, mustBeFinite} = 0.08
end

motion = readtable(fullfile(runDir, "motion.csv"));
targets = [2.30; 2.42; 2.44];
outDir = fullfile(runDir, "matlab");
[comparison, ~] = evaluate_rover_tether(fullfile(runDir, "measurements.csv"), outDir);
channels = ["anchor_az", "anchor_el", "rover_az", "rover_el"];
plateaus = table(targets, 'VariableNames', {'target_radius_m'});
plateaus.samples = zeros(size(targets));
plateaus.mean_slack_m = nan(size(targets));
phase = repmat("transition", height(comparison), 1);
phase(comparison.sim_time_ns < motion.sim_time_ns(1)) = "initial_settling";
phase(comparison.sim_time_ns > motion.sim_time_ns(end)) = "final_hold";
for channel = channels
    for suffix = ["_measured_deg", "_theory_deg", "_rms_error_deg"]
        plateaus.(channel + suffix) = nan(size(targets));
    end
end

for k = 1:numel(targets)
    held = find(abs(motion.radial_target_m - targets(k)) < 1e-6 & motion.radial_hold_s >= 0);
    if isempty(held) || motion.radial_hold_s(held(end)) < 8
        error("RoverTether:IncompleteHold", "Wait for the complete 8 s hold at %.2f m.", targets(k));
    end
    stop = motion.sim_time_ns(held(end));
    use = comparison.sim_time_ns >= stop - 3e9 & comparison.sim_time_ns <= stop;
    start = stop - motion.radial_hold_s(held(end))*1e9;
    phase(comparison.sim_time_ns >= start & comparison.sim_time_ns <= stop) = "hold_transient";
    phase(use) = "settled_" + compose("%.2f", targets(k));
    stamps = comparison.sim_time_ns(use);
    if numel(stamps) < 2 || max(stamps) - min(stamps) < 2.8e9
        error("RoverTether:MissingSamples", "Incomplete sensor log for the %.2f m hold.", targets(k));
    end
    sample = comparison(use, :);
    delta = sample{:, ["rover_mount_x_m", "rover_mount_y_m", "rover_mount_z_m"]} ...
        - sample{:, ["anchor_mount_x_m", "anchor_mount_y_m", "anchor_mount_z_m"]};
    plateaus.samples(k) = height(sample);
    plateaus.mean_slack_m(k) = mean(sample.tether_length_m - vecnorm(delta, 2, 2));
    for channel = channels
        measured = sample.(channel + "_deg");
        predicted = sample.(channel + "_theory_deg");
        errorDeg = sample.(channel + "_theory_error_deg");
        if endsWith(channel, "_az")
            angleMean = @(values) atan2d(mean(sind(values), 'omitnan'), ...
                mean(cosd(values), 'omitnan'));
        else
            angleMean = @(values) mean(values, 'omitnan');
        end
        plateaus.(channel + "_measured_deg")(k) = angleMean(measured);
        plateaus.(channel + "_theory_deg")(k) = angleMean(predicted);
        plateaus.(channel + "_rms_error_deg")(k) = sqrt(mean(errorDeg.^2, 'omitnan'));
    end
end
writetable(plateaus, fullfile(outDir, "plateau_metrics.csv"));
disp(plateaus);
[comparison, phases, bins] = diagnose_rover_elevation(comparison, phase, terminalSpan, outDir);
end
