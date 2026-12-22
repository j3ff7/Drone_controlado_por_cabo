function [lambda] = tension_calc(dx,dy,dz,L)
% Computes the tension given the 3D location (dx,dy,dz) from the tether 
% reel to the drone, and the tether length (L).

x0 = [1];       % Initial lambda value (choose a feasable value, e.g. x0=1)

params = [dx,dy,dz,L];
f = @(x0) lambda_func(x0,params); % function of dummy variable y
lambda = fsolve(f,x0);

