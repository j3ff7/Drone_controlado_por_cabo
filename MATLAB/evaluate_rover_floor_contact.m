function summary = evaluate_rover_floor_contact(runDir, showPlots)
%EVALUATE_ROVER_FLOOR_CONTACT Assess terminal angles on entry and exit.
arguments
    runDir (1,1) string
    showPlots (1,1) logical = usejava('desktop')
end

outputDir = fullfile(runDir, "matlab");
data = evaluate_rover_tether(fullfile(runDir, "measurements.csv"), ...
    outputDir, false, false, false);
motion = readtable(fullfile(runDir, "motion.csv"));
contacts = readtable(fullfile(runDir, "contacts.csv"));
assert(~isempty(contacts), 'No physical cable-floor contacts were recorded.');
assert(max(motion.radial_visit) == 9 && motion.radial_hold_s(end) >= 8, ...
    'The nine-stop round trip is incomplete.');

t = data.sim_s;
origin = double(data.sim_time_ns(1));
contactT = (double(contacts.sim_time_ns) - origin) * 1e-9;
radius = hypot(data.rover_x_m, data.rover_y_m);
[~, first] = min(contactT);
[~, last] = max(contactT);
radiiAtEdges = interp1(t, radius, contactT([first last]));
fprintf("First contact: %.3f s at %.3f m; last: %.3f s at %.3f m.\n", ...
    contactT(first), radiiAtEdges(1), contactT(last), radiiAtEdges(2));
% Contact messages are events, not an uninterrupted binary state. Comparing
% within short windows also excludes observed contact from the free model.
window = 0.05;
contactNear = false(size(t));
for j = 1:numel(t)
    contactNear(j) = any(abs(contactT - t(j)) <= window);
end
data.floor_contact_near_sample = contactNear;
data.free_reference_valid = ~contactNear & (data.theory_status == "valid" | data.theory_status == "taut");
for channel = ["anchor_az", "anchor_el", "rover_az", "rover_el"]
    data.(channel + "_theory_deg")(~data.free_reference_valid) = NaN;
    data.(channel + "_theory_error_deg")(~data.free_reference_valid) = NaN;
end
writetable(data, fullfile(outputDir, "floor_contact_comparison.csv"));

values = nan(9, 13);
for visit = 1:9
    rows = find(motion.radial_visit == visit & motion.radial_hold_s >= 8);
    assert(~isempty(rows), 'Visit %d did not complete its hold.', visit);
    stop = double(motion.sim_time_ns(rows(end)));
    samples = double(data.sim_time_ns) >= stop - 3e9 & double(data.sim_time_ns) <= stop;
    assert(nnz(samples) >= 50, 'Missing sensor samples in visit %d.', visit);
    events = double(contacts.sim_time_ns) >= stop - 3e9 ...
        & double(contacts.sim_time_ns) <= stop;
    free = samples & data.free_reference_valid;
    values(visit,:) = [visit, motion.radial_target_m(rows(end)), nnz(samples), ...
        numel(unique(string(contacts.segment(events)))), nnz(events), nnz(free), ...
        mean(data.anchor_el_deg(samples)), mean(data.rover_el_deg(samples)), ...
        peak(data.anchor_el_link_error_deg(samples)), peak(data.rover_el_link_error_deg(samples)), ...
        min(data.clearance_lower_bound_m(samples)), ...
        rms_error(data.anchor_el_theory_error_deg(free)), ...
        rms_error(data.rover_el_theory_error_deg(free))];
end
summary = array2table(values, 'VariableNames', ["visit", "target_m", "samples", ...
    "segments_touching", "contact_events", "free_reference_samples", ...
    "anchor_el_deg", "rover_el_deg", "anchor_link_max_error_deg", ...
    "rover_link_max_error_deg", "min_clearance_estimate_m", ...
    "anchor_free_reference_rms_deg", "rover_free_reference_rms_deg"]);
writetable(summary, fullfile(outputDir, "floor_contact_plateaus.csv"));
disp(summary);

fig = figure('Visible', 'off', 'Color', 'white', 'Position', [100 100 1100 900], ...
    'Name', 'Rover floor-contact round trip', 'NumberTitle', 'off');
layout = tiledlayout(fig, 4, 2, 'TileSpacing', 'compact');
axesList = gobjects(8,1);
axesList(1) = nexttile(layout);
plot(t, radius);
hold on;
stairs((double(motion.sim_time_ns)-origin)*1e-9, motion.radial_target_m, '--');
ylabel('Radius (m)');
legend('Measured', 'Target', 'Location', 'best');
axesList(2) = nexttile(layout);
plot(t, data.clearance_lower_bound_m);
hold on;
scatter(contactT, zeros(size(contactT)), 5, [0.78 0.29 0.10], 'filled');
ylabel('Height above floor (m)');
legend('Clearance estimate', 'Physical contact events', 'Location', 'best');
names = ["anchor", "rover"];
symbols = ["\beta_a", "\beta_r"];
azSymbols = ["\alpha_a", "\alpha_r"];
for k = 1:2
    channel = names(k) + "_el";
    axesList(2+k) = nexttile(layout);
    plot(t, data.(channel + "_deg"));
    hold on;
    plot(t, data.(channel + "_theory_deg"), '--');
    title("$" + symbols(k) + "$", 'Interpreter', 'latex');
    ylabel('Elevation (deg)');
    if k == 1
        legend('Measured', 'Free catenary, where valid', 'Location', 'best');
    end
end
for k = 1:2
    axesList(4+k) = nexttile(layout);
    azimuth = data.(names(k) + "_az_deg");
    center = 0;
    if k == 2
        center = 180;
    end
    azimuth = center + mod(azimuth - center + 180, 360) - 180;
    plot(t, azimuth);
    ylim([min([azimuth; center-0.05]), max([azimuth; center+0.05])]);
    title("$" + azSymbols(k) + "$", 'Interpreter', 'latex');
    ylabel('Azimuth (deg)');
end
for k = 1:2
    channel = names(k) + "_el";
    axesList(6+k) = nexttile(layout);
    plot(t, data.(channel + "_link_error_deg"));
    title("$\Delta " + symbols(k) + "$ vs. terminal link", 'Interpreter', 'latex');
    ylabel('Error (deg)');
end
linkaxes(axesList, 'x');
for ax = axesList'
    grid(ax, 'on');
end
xlabel(layout, 'Elapsed simulation time (s)');
exportgraphics(fig, fullfile(outputDir, "floor_contact.png"), 'Resolution', 160);
if showPlots
    fig.Visible = 'on';
else
    close(fig);
end
end

function value = peak(x)
value = max(abs(x), [], 'omitnan');
end

function value = rms_error(x)
value = sqrt(mean(x.^2, 'omitnan'));
end
