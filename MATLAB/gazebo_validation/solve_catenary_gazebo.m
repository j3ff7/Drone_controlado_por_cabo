function solution = solve_catenary_gazebo(p_anchor, p_drone, cable_length, rho, gravity, s_normalized)
%SOLVE_CATENARY_GAZEBO Free-hanging 3-D catenary matching Gazebo endpoints.
% Points and tangents are oriented from the terrestrial endpoint to the drone.

p_anchor = reshape(double(p_anchor), 1, 3);
p_drone = reshape(double(p_drone), 1, 3);
s_normalized = reshape(double(s_normalized), [], 1);
delta = p_drone - p_anchor;
horizontal_span = hypot(delta(1), delta(2));
vertical_span = delta(3);
straight_distance = norm(delta);

if cable_length + 1e-10 < straight_distance
    error('Cable length %.9g m is shorter than endpoint distance %.9g m.', ...
        cable_length, straight_distance);
end

if horizontal_span < 1e-9
    error(['The free-catenary parameterization is singular for a vertical ', ...
        'horizontal span below 1e-9 m.']);
end

if cable_length - straight_distance < 1e-8
    direction = delta / straight_distance;
    points = p_anchor + s_normalized .* delta;
    solution = pack_solution(points, direction, direction, Inf, Inf, ...
        horizontal_span, vertical_span, straight_distance, cable_length);
    return;
end

projected_arc = sqrt(cable_length^2 - vertical_span^2);
if projected_arc <= horizontal_span
    error('Invalid catenary geometry: projected arc must exceed horizontal span.');
end

% Solve 2*a*sinh(R/(2*a)) = sqrt(L^2-dz^2) in log(a). The lower
% bound keeps sinh finite while retaining a positive residual.
a_low = max(horizontal_span / 1400.0, 1e-12);
a_high = max([horizontal_span, cable_length, 1.0]) * 1e8;
residual = @(log_a) 2.0 * exp(log_a) .* ...
    sinh(horizontal_span ./ (2.0 * exp(log_a))) - projected_arc;
log_a = fzero(residual, [log(a_low), log(a_high)]);
lambda = exp(log_a);

half_term = 2.0 * lambda * sinh(horizontal_span / (2.0 * lambda));
x0 = horizontal_span / 2.0 - lambda * asinh(vertical_span / half_term);
s0 = sinh(-x0 / lambda);
s_arc = s_normalized * cable_length;
x = x0 + lambda * asinh(s_arc / lambda + s0);
z = lambda * (cosh((x - x0) / lambda) - cosh(-x0 / lambda));

horizontal_hat = [delta(1), delta(2), 0.0] / horizontal_span;
points = p_anchor + x .* horizontal_hat + z .* [0.0, 0.0, 1.0];

slope_anchor = sinh(-x0 / lambda);
slope_drone = sinh((horizontal_span - x0) / lambda);
t_anchor = unit_tangent(horizontal_hat, slope_anchor);
t_drone = unit_tangent(horizontal_hat, slope_drone);
horizontal_tension = rho * gravity * lambda;

solution = pack_solution(points, t_anchor, t_drone, lambda, ...
    horizontal_tension, horizontal_span, vertical_span, ...
    straight_distance, cable_length);
end

function tangent = unit_tangent(horizontal_hat, slope)
tangent = horizontal_hat + slope * [0.0, 0.0, 1.0];
tangent = tangent / norm(tangent);
end

function solution = pack_solution(points, t_anchor, t_drone, lambda, H, R, dz, d, L)
solution.points = points;
solution.t_anchor = t_anchor;
solution.t_drone = t_drone;
solution.lambda_m = lambda;
solution.horizontal_tension_N = H;
solution.horizontal_span_m = R;
solution.vertical_span_m = dz;
solution.straight_distance_m = d;
solution.slack_m = L - d;
end

