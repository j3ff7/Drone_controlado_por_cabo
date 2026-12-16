function [angles, lowestZ, status, profile, chordAngles] = rover_tether_reference(anchor, rover, L, qA, qR, span)
%ROVER_TETHER_REFERENCE Analytic endpoint directions for a uniform cable.
% Quaternions are sensor-to-world (xyzw). Both directions point into the cable.
% Gravity acts along -Z; floor at z=0; no bending stiffness, stretch or contact.

angles = nan(1, 4);
lowestZ = NaN;
status = "invalid_geometry";
profile = [];
chordAngles = nan(1,4);
if nargout > 4 && (nargin < 6 || ~isfinite(span) || span <= 0 || span > L)
    error("RoverTether:InvalidSpan", "The comparison span must be positive and no longer than the tether.");
end
delta = rover - anchor;
D = hypot(delta(1), delta(2));
chord = norm(delta);
if any(~isfinite([anchor, rover, L, qA, qR])) || ...
        L <= 0 || chord > L + 1e-8 || min(norm(qA), norm(qR)) < 1e-10
    return;
end
if D < 1e-9
    status = "vertical_span";
    return;
end
if L - chord < 1e-8
    tA = delta / chord;
    tR = -tA;
    lowestZ = min(anchor(3), rover(3));
    status = "taut";
    if nargout > 3
        profile = [0, anchor(3); D, rover(3)];
    end
    chordA = tA;
    chordR = tR;
else
    projectedArc = sqrt((L - abs(delta(3))) * (L + abs(delta(3))));
    % u = D/(2*a), where a is the catenary scale. Solve sinh(u)/u = projectedArc/D.
    target = log(projectedArc / D);
    residual = @(logU) sinh_ratio_log(exp(logU)) - target;
    u = exp(fzero(residual, [log(1e-9), log(700)]));
    a = D / (2*u);
    shift = asinh(delta(3) / projectedArc);
    left = shift - u;
    right = shift + u;
    lowestZ = min(anchor(3), rover(3));
    if left < 0 && right > 0
        lowestZ = anchor(3) - 2*a*sinh(left/2)^2;
    end
    horizontal = [delta(1:2) / D, 0];
    tA = horizontal / cosh(left) + [0 0 tanh(left)];
    tR = -horizontal / cosh(right) - [0 0 tanh(right)];
    status = "valid";
    if nargout > 3
        x = linspace(0, D, 301)';
        % Difference of cosh values, expressed as a product for small sag.
        z = anchor(3) + 2*a*sinh(left + x/(2*a)).*sinh(x/(2*a));
        profile = [x, z];
    end
    if nargout > 4
        % Move inward by arc length, then use the secant inclination.
        aInside = asinh(sinh(left) + span/a);
        rInside = asinh(sinh(right) - span/a);
        slopeA = secant_slope(left, aInside);
        slopeR = secant_slope(right, rInside);
        chordA = (horizontal + [0 0 slopeA]) / hypot(1, slopeA);
        chordR = (-horizontal - [0 0 slopeR]) / hypot(1, slopeR);
    end
end
if lowestZ <= 0
    status = "floor_contact";
    return;
end
angles = [local_angles(tA, qA), local_angles(tR, qR)];
if nargout > 4
    chordAngles = [local_angles(chordA, qA), local_angles(chordR, qR)];
end
end

function slope = secant_slope(u, v)
half = (v-u)/2;
if half == 0
    slope = sinh(u);
else
    slope = sinh((u+v)/2) * sinh(half)/half;
end
end

function result = sinh_ratio_log(u)
if u < 1e-3
    result = log1p(u^2/6 + u^4/120);
else
    result = log(sinh(u)) - log(u);
end
end

function angles = local_angles(world, q)
q = q / norm(q);
v = -q(1:3);
t = 2 * cross(v, world);
local = world + q(4)*t + cross(v, t);
horizontal = hypot(local(1), local(2));
azimuth = NaN;
if horizontal > 1e-6
    azimuth = atan2d(local(2), local(1));
end
angles = [azimuth, atan2d(-local(3), horizontal)];
end
