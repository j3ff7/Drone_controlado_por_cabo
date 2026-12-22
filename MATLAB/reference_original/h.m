function y = h(lambda,xState)
% Function [y] = func_pls_ti(satsXYZ, prData, nomXYZ, clkBiasNom) 
% Evaluates the nonlinear function h(x) at current 'k' step from state 'x'.
% -------------------------------------------------------------------------
% INPUT:
%   NAME    DIMENSION   DESCRIPTION
%	xState  (9,1)       - state vector
%   lambda  (1,1)       - constant,[m]
%
% OUTPUT:
%	y       (5,1)       - Output vector, [m]
%
% ------------------------------ [ABOUT] ----------------------------------
% AUTHOR:           Rogerio R. Lima
% DATE & PLACE:     May/2020 @ WVU - Morgantown
% =========================================================================

x = xState(1);
y = xState(2);
z = xState(3);
vx = xState(4);
vy = xState(5);
vz = xState(6);
psi = xState(7);
d_beta_t = xState(8);
d_beta_d = xState(9);

y = [ sqrt( 4*lambda^2*sinh( sqrt(x^2 + y^2)/(2*lambda))^2 + z^2 )
      atan2(y,x)
      atan2(z,sqrt(x^2 + y^2)) + d_beta_t
      psi - atan2(y,x)
      atan2(z,sqrt(x^2 + y^2)) + d_beta_d]; 
