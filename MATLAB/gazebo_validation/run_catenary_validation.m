function run_catenary_validation(run_dir)
%RUN_CATENARY_VALIDATION Compare a captured Gazebo chain with a catenary.

run_dir = char(run_dir);
configuration = jsondecode(fileread(fullfile(run_dir, 'configuration.json')));
gz_table = readtable(fullfile(run_dir, 'gazebo_chain.csv'));
s_gz = gz_table.s_normalized;
p_gz = [gz_table.x_m, gz_table.y_m, gz_table.z_m];

L = configuration.gazebo_parameters.total_length_m;
rho = configuration.gazebo_parameters.linear_density_kg_m;
g = configuration.gazebo_parameters.gravity_m_s2;
window_m = configuration.analysis.tangent_window_m;
p_anchor = p_gz(1, :);
p_drone = p_gz(end, :);

reference = solve_catenary_gazebo(p_anchor, p_drone, L, rho, g, s_gz);
p_ref = reference.points;
writetable(table(s_gz, p_ref(:,1), p_ref(:,2), p_ref(:,3), ...
    'VariableNames', {'s_normalized','x_m','y_m','z_m'}), ...
    fullfile(run_dir, 'matlab_chain.csv'));

% Shape errors use common normalized arc-length coordinates.
s_common = linspace(0.0, 1.0, 201)';
p_gz_common = interp1(s_gz, p_gz, s_common, 'linear');
p_ref_common = solve_catenary_gazebo( ...
    p_anchor, p_drone, L, rho, g, s_common).points;
shape_error = vecnorm(p_gz_common - p_ref_common, 2, 2);

t_anchor_gz = endpoint_tangent(p_gz, s_gz * L, window_m, true);
t_drone_gz = endpoint_tangent(p_gz, s_gz * L, window_m, false);
t_anchor_ref = endpoint_tangent(p_ref, s_gz * L, window_m, true);
t_drone_ref = endpoint_tangent(p_ref, s_gz * L, window_m, false);

angles.anchor_gazebo = angle_record(t_anchor_gz);
angles.anchor_matlab = angle_record(t_anchor_ref);
angles.drone_gazebo = angle_record(t_drone_gz);
angles.drone_matlab = angle_record(t_drone_ref);
angles.anchor_matlab_exact = angle_record(reference.t_anchor);
angles.drone_matlab_exact = angle_record(reference.t_drone);
angles.convention = struct( ...
    'direction', 'terrestrial endpoint to drone', ...
    'azimuth', 'atan2(t_y,t_x)', ...
    'elevation', 'atan2(t_z,hypot(t_x,t_y))', ...
    'frame', 'Gazebo world ENU');
write_json(fullfile(run_dir, 'angles.json'), angles);

metrics.shape_rms_m = sqrt(mean(shape_error.^2));
metrics.shape_max_m = max(shape_error);
metrics.anchor_tangent_error_deg = vector_angle_deg(t_anchor_gz, t_anchor_ref);
metrics.drone_tangent_error_deg = vector_angle_deg(t_drone_gz, t_drone_ref);
metrics.anchor_azimuth_error_deg = wrap_deg( ...
    angles.anchor_gazebo.azimuth_deg - angles.anchor_matlab.azimuth_deg);
metrics.anchor_elevation_error_deg = ...
    angles.anchor_gazebo.elevation_deg - angles.anchor_matlab.elevation_deg;
metrics.drone_azimuth_error_deg = wrap_deg( ...
    angles.drone_gazebo.azimuth_deg - angles.drone_matlab.azimuth_deg);
metrics.drone_elevation_error_deg = ...
    angles.drone_gazebo.elevation_deg - angles.drone_matlab.elevation_deg;
metrics.lambda_m = reference.lambda_m;
metrics.horizontal_tension_N = reference.horizontal_tension_N;
metrics.endpoint_distance_m = reference.straight_distance_m;
metrics.geometric_slack_m = reference.slack_m;
metrics.tangent_window_m = window_m;
metrics.minimum_gazebo_z_m = min(p_gz(:,3));
metrics.minimum_matlab_z_m = min(p_ref(:,3));
metrics.gazebo_near_ground = metrics.minimum_gazebo_z_m <= ...
    configuration.analysis.ground_z_m + configuration.analysis.ground_contact_tolerance_m;
metrics.free_catenary_intersects_ground = metrics.minimum_matlab_z_m <= ...
    configuration.analysis.ground_z_m;
metrics.free_catenary_assumptions_valid = ~metrics.free_catenary_intersects_ground;
write_json(fullfile(run_dir, 'metrics.json'), metrics);

make_shape_plot(run_dir, p_gz, p_ref);
make_angle_plot(run_dir, angles);

fprintf('shape RMS: %.6f m\n', metrics.shape_rms_m);
fprintf('shape max: %.6f m\n', metrics.shape_max_m);
fprintf('anchor tangent error: %.3f deg\n', metrics.anchor_tangent_error_deg);
fprintf('drone tangent error: %.3f deg\n', metrics.drone_tangent_error_deg);
fprintf('inferred horizontal tension: %.6f N\n', metrics.horizontal_tension_N);
end

function tangent = endpoint_tangent(points, arc, window_m, at_anchor)
if at_anchor
    selected = points(arc <= arc(1) + window_m + 1e-12, :);
    expected = points(end,:) - points(1,:);
else
    selected = points(arc >= arc(end) - window_m - 1e-12, :);
    expected = points(end,:) - points(1,:);
end
if size(selected, 1) < 2
    error('Tangent window contains fewer than two points.');
end
centered = selected - mean(selected, 1);
[~,~,V] = svd(centered, 0);
tangent = V(:,1)';
if dot(tangent, expected) < 0
    tangent = -tangent;
end
tangent = tangent / norm(tangent);
end

function record = angle_record(tangent)
record.t_hat_world = reshape(tangent, 1, 3);
record.azimuth_deg = rad2deg(atan2(tangent(2), tangent(1)));
record.elevation_deg = rad2deg(atan2(tangent(3), hypot(tangent(1), tangent(2))));
end

function angle = vector_angle_deg(a, b)
angle = rad2deg(acos(max(-1.0, min(1.0, dot(a,b)/(norm(a)*norm(b))))));
end

function angle = wrap_deg(angle)
angle = mod(angle + 180.0, 360.0) - 180.0;
end

function write_json(path, value)
fid = fopen(path, 'w');
if fid < 0
    error('Unable to open %s for writing.', path);
end
cleanup = onCleanup(@() fclose(fid));
fprintf(fid, '%s\n', jsonencode(value, 'PrettyPrint', true));
end

function make_shape_plot(run_dir, p_gz, p_ref)
fig = figure('Visible', 'off', 'Color', 'white');
plot3(p_gz(:,1), p_gz(:,2), p_gz(:,3), 'ko-', 'DisplayName', 'Gazebo'); hold on;
plot3(p_ref(:,1), p_ref(:,2), p_ref(:,3), 'r-', 'LineWidth', 1.7, ...
    'DisplayName', 'MATLAB catenary');
plot3(p_gz(1,1), p_gz(1,2), p_gz(1,3), 'bs', 'MarkerFaceColor', 'b', ...
    'DisplayName', 'Terrestrial endpoint');
plot3(p_gz(end,1), p_gz(end,2), p_gz(end,3), 'gd', 'MarkerFaceColor', 'g', ...
    'DisplayName', 'Drone endpoint');
axis equal; grid on; xlabel('x ENU [m]'); ylabel('y ENU [m]'); zlabel('z ENU [m]');
legend('Location', 'best'); title('Gazebo vs analytical catenary'); view(35, 25);
print(fig, fullfile(run_dir, 'comparison_3d.png'), '-dpng', '-r160');
close(fig);
end

function make_angle_plot(run_dir, angles)
values = [ ...
    angles.anchor_matlab.azimuth_deg, angles.anchor_gazebo.azimuth_deg; ...
    angles.anchor_matlab.elevation_deg, angles.anchor_gazebo.elevation_deg; ...
    angles.drone_matlab.azimuth_deg, angles.drone_gazebo.azimuth_deg; ...
    angles.drone_matlab.elevation_deg, angles.drone_gazebo.elevation_deg];
fig = figure('Visible', 'off', 'Color', 'white');
bar(values); grid on; ylabel('Angle [deg]');
set(gca, 'XTickLabel', {'anchor az','anchor el','drone az','drone el'});
legend({'MATLAB','Gazebo'}, 'Location', 'best');
title('Endpoint angle comparison');
print(fig, fullfile(run_dir, 'angle_comparison.png'), '-dpng', '-r160');
close(fig);
end

