function F = nlsolver(x)
% x(1) = beta_t
% x(2) = beta_d
% c(1) = x
% c(2) = y
% c(3) = z
% c(4) = lambda

% r = sqrt( c(1)^2 + c(2)^2 );
% z = c(3);
% k = c(4);

% nlsolver([0.9713 1.4639]) % must be zero

rho = 60e-3;    % Linear mass density (Cable 14 AWG pure copper), [kg/m]
g = 9.81;       % Gravity acceleration, [m/s^2]
T0 = 1;         % Cable tension, [N] 
k = T0/(rho*g); % Constant, [m]

r = 2.9798;
z = 12.9138;

F(1) = k*( cosh(asinh( tan(x(2) ))) - cosh(asinh( tan(x(1) )))) - z;
F(2) = k*( asinh( tan(x(2) )) - asinh( tan(x(1) )) ) - r;