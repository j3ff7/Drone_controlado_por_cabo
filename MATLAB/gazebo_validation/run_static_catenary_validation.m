function run_static_catenary_validation(run_dir)
%RUN_STATIC_CATENARY_VALIDATION Compare the isolated Gazebo fixture to T0=2 N.

run_dir = char(run_dir);
configuration = jsondecode(fileread(fullfile(run_dir, 'configuration.json')));
gz_angles = jsondecode(fileread(fullfile(run_dir, 'gazebo_angles.json')));
gz_table = readtable(fullfile(run_dir, 'gazebo_chain.csv'));
s_gz = gz_table.s_normalized;
p_gz = [gz_table.x_m, gz_table.y_m, gz_table.z_m];

p_anchor = reshape(configuration.test_fixture.lower_anchor_m, 1, 3);
p_upper = reshape(configuration.test_fixture.upper_anchor_target_m, 1, 3);
T0 = configuration.matlab.horizontal_tension_N;
rho = configuration.gazebo.linear_density_kg_m;
gravity = configuration.gazebo.gravity_m_s2;
reference = solve_catenary_tension_gazebo( ...
    p_anchor, p_upper, T0, rho, gravity, s_gz);
p_ref = reference.points;

writetable(table(s_gz, p_ref(:,1), p_ref(:,2), p_ref(:,3), ...
    'VariableNames', {'s_normalized','x_m','y_m','z_m'}), ...
    fullfile(run_dir, 'matlab_chain.csv'));

matlab_angles.anchor = angle_record(reference.t_anchor);
matlab_angles.upper = angle_record(reference.t_upper);
matlab_angles.convention = struct( ...
    'direction', 'lower physical anchor to upper attachment', ...
    'frame', 'Gazebo world ENU', ...
    'azimuth', 'atan2(t_y,t_x)', ...
    'elevation', 'atan2(t_z,hypot(t_x,t_y))');
matlab_angles.horizontal_tension_N = T0;
matlab_angles.lambda_m = reference.lambda_m;
matlab_angles.arc_length_m = reference.arc_length_m;
matlab_angles.translation_from_original = ...
    reshape(configuration.matlab.translation_applied_m, 1, 3);
write_json(fullfile(run_dir, 'matlab_angles.json'), matlab_angles);

s_common = linspace(0.0, 1.0, 201)';
p_gz_common = interp1(s_gz, p_gz, s_common, 'linear');
p_ref_common = solve_catenary_tension_gazebo( ...
    p_anchor, p_upper, T0, rho, gravity, s_common).points;
shape_error = vecnorm(p_gz_common - p_ref_common, 2, 2);

metrics.shape_rms_m = sqrt(mean(shape_error.^2));
metrics.shape_max_m = max(shape_error);
metrics.anchor_tangent_error_deg = vector_angle_deg( ...
    reshape(gz_angles.anchor.t_hat_world, 1, 3), reference.t_anchor);
metrics.upper_tangent_error_deg = vector_angle_deg( ...
    reshape(gz_angles.upper.t_hat_world, 1, 3), reference.t_upper);
metrics.anchor_azimuth_error_deg = wrap_deg( ...
    gz_angles.anchor.azimuth_deg - matlab_angles.anchor.azimuth_deg);
metrics.anchor_elevation_error_deg = ...
    gz_angles.anchor.elevation_deg - matlab_angles.anchor.elevation_deg;
metrics.upper_azimuth_error_deg = wrap_deg( ...
    gz_angles.upper.azimuth_deg - matlab_angles.upper.azimuth_deg);
metrics.upper_elevation_error_deg = ...
    gz_angles.upper.elevation_deg - matlab_angles.upper.elevation_deg;
metrics.matlab_arc_length_m = reference.arc_length_m;
metrics.gazebo_nominal_length_m = configuration.gazebo.total_length_m;
metrics.length_mismatch_m = reference.arc_length_m - configuration.gazebo.total_length_m;
metrics.upper_target_error_m = configuration.static_equilibrium.upper_target_error_m;
metrics.maximum_chain_drift_m = configuration.static_equilibrium.maximum_chain_drift_m;
metrics.constraint_force_N = configuration.static_equilibrium.constraint_force_N;
metrics.constraint_saturated = configuration.static_equilibrium.constraint_saturated;
write_json(fullfile(run_dir, 'metrics.json'), metrics);

make_comparison_plot(run_dir, p_gz, p_ref, ...
    reshape(gz_angles.anchor.t_hat_world, 1, 3), ...
    reshape(gz_angles.upper.t_hat_world, 1, 3), ...
    reference.t_anchor, reference.t_upper);

fprintf('MATLAB arc length at T0=%.3f N: %.9f m\n', T0, reference.arc_length_m);
fprintf('Gazebo nominal length: %.9f m\n', configuration.gazebo.total_length_m);
fprintf('shape RMS: %.6f m\n', metrics.shape_rms_m);
fprintf('shape max: %.6f m\n', metrics.shape_max_m);
fprintf('anchor tangent error: %.3f deg\n', metrics.anchor_tangent_error_deg);
fprintf('upper tangent error: %.3f deg\n', metrics.upper_tangent_error_deg);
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

function make_comparison_plot(run_dir, p_gz, p_ref, ta_gz, tu_gz, ta_ref, tu_ref)
fig = figure('Visible', 'off', 'Color', 'white');
plot3(p_gz(:,1), p_gz(:,2), p_gz(:,3), 'ko-', 'DisplayName', 'Gazebo'); hold on;
plot3(p_ref(:,1), p_ref(:,2), p_ref(:,3), 'r-', 'LineWidth', 2, ...
    'DisplayName', 'MATLAB T_0=2 N');
plot3(0,0,0,'bs','MarkerFaceColor','b','DisplayName','Lower anchor');
plot3(0,1.5,2,'gd','MarkerFaceColor','g','DisplayName','Upper target');
scale = 0.35;
quiver3(p_gz(1,1),p_gz(1,2),p_gz(1,3),ta_gz(1),ta_gz(2),ta_gz(3),scale,'k','LineWidth',1.4,'DisplayName','Gazebo tangents');
quiver3(p_gz(end,1),p_gz(end,2),p_gz(end,3),tu_gz(1),tu_gz(2),tu_gz(3),scale,'k','LineWidth',1.4,'HandleVisibility','off');
quiver3(p_ref(1,1),p_ref(1,2),p_ref(1,3),ta_ref(1),ta_ref(2),ta_ref(3),scale,'r','LineWidth',1.4,'DisplayName','MATLAB tangents');
quiver3(p_ref(end,1),p_ref(end,2),p_ref(end,3),tu_ref(1),tu_ref(2),tu_ref(3),scale,'r','LineWidth',1.4,'HandleVisibility','off');
axis equal; grid on; xlabel('x ENU [m]'); ylabel('y ENU [m]'); zlabel('z ENU [m]');
title('Static tether: Gazebo vs MATLAB catenary'); legend('Location','best'); view(40,25);
print(fig, fullfile(run_dir, 'catenary_comparison_3d.png'), '-dpng', '-r180');
close(fig);
end

