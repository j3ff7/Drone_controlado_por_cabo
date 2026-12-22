function F = lambda_func(x,p)
% Tether length function used to compute the tether parameter "lambda".

dx = p(1);
dy = p(2);
dz = p(3);
L = p(4);

dr = norm([dx dy]);

lambda = x;

F = sqrt( 4*lambda^2*sinh( dr/(2*lambda))^2 + dz^2 ) - L;