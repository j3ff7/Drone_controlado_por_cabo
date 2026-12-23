function test_tether_catenary_profile
%TEST_TETHER_CATENARY_PROFILE Known analytic cable, rotation and invalid geometry.
a = 1.3; left = -0.7; right = 1.1;
L = a*(sinh(right)-sinh(left));
s = linspace(0,L,31)';
u = asinh(sinh(left)+s/a);
origin = [0.4 -0.2 1.7];
direction = [cos(.8) sin(.8) 0];
truth = origin + a*(u-left).*direction + [zeros(numel(s),2),a*(cosh(u)-cosh(left))];
[p,t,state] = tether_catenary_profile(truth(1,:),truth(end,:),L,s);
assert(state == "valid" && max(abs(p-truth),[],'all') < 1e-10);
assert(norm(t(1,:) - (direction/cosh(left)+[0 0 tanh(left)])) < 1e-10);
assert(norm(t(2,:) - (-direction/cosh(right)-[0 0 tanh(right)])) < 1e-10);
[q,~,state] = tether_catenary_profile(truth(end,:),truth(1,:),L,s);
assert(state == "valid" && max(abs(q-flipud(truth)),[],'all') < 1e-10);
[~,~,state] = tether_catenary_profile([0 0 1],[0 0 2],2,[0;2]);
assert(state == "invalid_geometry");
[~,~,state] = tether_catenary_profile([0 0 1],[2 0 1],1,[0;1]);
assert(state == "invalid_geometry");
fprintf('Arc-length catenary profile tests passed.\n');
end
