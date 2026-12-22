function F = xyz2betas(x,c)
% x(1) = beta_t
% x(2) = beta_d
% c(1) = x
% c(2) = y
% c(3) = z
% c(4) = lambda

r = sqrt( c(1)^2 + c(2)^2 );
z = c(3);
k = c(4);
S = sqrt( 4*k^2*sinh( sqrt(c(1)^2 + c(2)^2)/(2*k))^2 + c(3)^2 );

% nlsolver([0.9713 1.4639]) % must be zero

% r = 2.9798;
% z = 12.9138;

% F(1) = delta_z
% F(2) = delta_r
% F(3) = delta_S

F(1) = k*( cosh(asinh( tan(x(2) ))) - cosh(asinh( tan(x(1) )))) - z;
F(2) = k*( asinh( tan(x(2) )) - asinh( tan(x(1) )) ) - r;
F(3) = k*( tan(x(2)) - tan(x(1)) ) - S;