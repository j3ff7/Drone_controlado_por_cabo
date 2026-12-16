function test_rover_tether_reference
%TEST_ROVER_TETHER_REFERENCE Check signs, frames and invalid geometry.

identity = [0 0 0 1];
roverYaw90 = [0 0 sind(45) cosd(45)];
[angles, zMin, status] = rover_tether_reference( ...
    [0 0 0.5], [2.3 0 0.5], 2.4, identity, roverYaw90);
assert(status == "valid");
assert(max(abs(angles - [0, 27.9031, 90, 27.9031])) < 1e-4);
assert(abs(zMin - 0.20194) < 1e-4);

[angles, ~, status] = rover_tether_reference( ...
    [0 0 0.5], [0 2.3 0.5], 2.4, identity, identity);
assert(status == "valid" && abs(angles(1) - 90) < 1e-10);
assert(abs(angles(3) + 90) < 1e-10);

% Shifted heights: compare to known analytic parameters a=2, x0=0.9.
a = 2;
left = -0.9 / a;
right = (2.3 - 0.9) / a;
dz = a * (cosh(right) - cosh(left));
L = a * (sinh(right) - sinh(left));
[angles, ~, status, profile] = rover_tether_reference( ...
    [0 0 1], [2.3 0 1+dz], L, identity, identity);
assert(status == "valid");
assert(abs(angles(2) - atand(-sinh(left))) < 1e-9);
assert(abs(angles(4) - atand(sinh(right))) < 1e-9);
assert(max(abs(profile([1 end],2) - [1; 1+dz])) < 1e-9);
span = 0.08;
[~, ~, ~, ~, secant] = rover_tether_reference( ...
    [0 0 1], [2.3 0 1+dz], L, identity, identity, span);
l2 = asinh(sinh(left) + span/a);
r2 = asinh(sinh(right) - span/a);
assert(abs(secant(2) - atan2d(cosh(left)-cosh(l2), l2-left)) < 1e-9);
assert(abs(secant(4) - atan2d(cosh(right)-cosh(r2), right-r2)) < 1e-9);

[angles, ~, status] = rover_tether_reference( ...
    [0 0 0.2], [2.3 0 0.2], 2.4, identity, identity);
assert(status == "floor_contact" && all(isnan(angles)));
[angles, ~, status] = rover_tether_reference( ...
    [0 0 0.5], [2.3 0 0.5], 2.3, identity, identity);
assert(status == "taut" && abs(angles(2)) < 1e-10);
[~, ~, status] = rover_tether_reference( ...
    [0 0 0.5], [0 0 1], 2.4, identity, identity);
assert(status == "vertical_span");
[~, ~, status] = rover_tether_reference( ...
    [0 0 0.5], [2.3 0 0.5], 2.2, identity, identity);
assert(status == "invalid_geometry");
fprintf("Rover tether reference tests passed.\n");
end
