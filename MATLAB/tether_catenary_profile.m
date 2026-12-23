function [points, tangents, status] = tether_catenary_profile(first, last, L, s)
%TETHER_CATENARY_PROFILE Ideal 3D catenary sampled at prescribed arc lengths.
% Endpoints are world positions; gravity is -Z. Tangents point inward.
% No measured angles or interior link positions enter this reference.
arguments
    first (1,3) double
    last (1,3) double
    L (1,1) double {mustBePositive, mustBeFinite}
    s (:,1) double
end
points = nan(numel(s), 3);
tangents = nan(2, 3);
status = "invalid_geometry";
if any(~isfinite([first last s'])) || any(s < 0 | s > L)
    return
end
d = last - first;
D = hypot(d(1), d(2));
if norm(d) >= L || D < 1e-9
    return  % no finite nonvertical free-hanging catenary
end
arc = sqrt((L - abs(d(3))) * (L + abs(d(3))));
target = log(arc / D);
u = exp(fzero(@(v) logSinhRatio(exp(v)) - target, [log(1e-9), log(700)]));
a = D / (2*u);
left = asinh(d(3)/arc) - u;
us = asinh(sinh(left) + s/a);
x = a * (us - left);
z = 2*a*sinh((us + left)/2).*sinh((us - left)/2);
direction = [d(1:2)/D 0];
points = first + x.*direction + [zeros(numel(s),2) z];
tangents = [direction/cosh(left) + [0 0 tanh(left)]; ...
    -direction/cosh(left + 2*u) - [0 0 tanh(left + 2*u)]];
status = "valid";
end

function value = logSinhRatio(u)
if u < 1e-3
    value = log1p(u^2/6 + u^4/120);
else
    value = log(sinh(u)) - log(u);
end
end
