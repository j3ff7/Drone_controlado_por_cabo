function solution = solve_catenary_tension_gazebo(p_anchor, p_upper, horizontal_tension, rho, gravity, s_normalized)
%SOLVE_CATENARY_TENSION_GAZEBO Catenary defined by H=T0 and two endpoints.
% The virtual catenary origin is eliminated analytically. Returned points are
% already translated to the physical Gazebo frame.

p_anchor = reshape(double(p_anchor), 1, 3);
p_upper = reshape(double(p_upper), 1, 3);
s_normalized = reshape(double(s_normalized), [], 1);
delta = p_upper - p_anchor;
R = hypot(delta(1), delta(2));
dz = delta(3);
if R < 1e-12
    error('Horizontal span must be nonzero for this catenary parameterization.');
end

lambda = horizontal_tension / (rho * gravity);
half_term = 2.0 * lambda * sinh(R / (2.0 * lambda));
x0 = R / 2.0 - lambda * asinh(dz / half_term);
sinh_start = sinh(-x0 / lambda);
arc_length = lambda * (sinh((R - x0) / lambda) - sinh_start);
s_arc = s_normalized * arc_length;
x = x0 + lambda * asinh(s_arc / lambda + sinh_start);
z = lambda * (cosh((x - x0) / lambda) - cosh(-x0 / lambda));

horizontal_hat = [delta(1), delta(2), 0.0] / R;
points = p_anchor + x .* horizontal_hat + z .* [0.0, 0.0, 1.0];
t_anchor = make_tangent(horizontal_hat, sinh(-x0 / lambda));
t_upper = make_tangent(horizontal_hat, sinh((R - x0) / lambda));

solution.points = points;
solution.t_anchor = t_anchor;
solution.t_upper = t_upper;
solution.lambda_m = lambda;
solution.horizontal_tension_N = horizontal_tension;
solution.arc_length_m = arc_length;
solution.virtual_origin_radial_m = x0;
solution.virtual_origin_z_m = -lambda * cosh(-x0 / lambda);
end

function tangent = make_tangent(horizontal_hat, slope)
tangent = horizontal_hat + slope * [0.0, 0.0, 1.0];
tangent = tangent / norm(tangent);
end

