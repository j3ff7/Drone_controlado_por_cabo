% Teste de cálculo análitico de Jacobianos
clear all
clc


syms lambda x y z vx vy vz psi d_r

% f = 0.5*[      -q1 -q2 -q3
%                 q0 -q3  q2
%                 q3  q0 -q1
%                -q2  q1  q0
%                 0   0   0
%                 0   0   0
%                 0   0   0 ]*[Wx-bWx; Wy-bWy; Wz-bWz]; 

% h= [ sqrt( 4*lambda^2*sinh( sqrt(x^2 + y^2)/(2*lambda))^2 + z^2 )
%      atan2(y,x)
%      atan2(z,sqrt(x^2 + y^2)) + d_beta_t
%      psi - atan2(y,x)
%     atan2(z,sqrt(x^2 + y^2)) + d_beta_d];  

h= [ sqrt( 4*lambda^2*sinh( sqrt(x^2 + y^2)/(2*lambda))^2 + z^2 )
     atan2(y,x)
     atan(sinh(d_r/lambda))
     psi - atan2(y,x)
     atan(sinh( (sqrt(x^2 + y^2) + d_r)/lambda ))];  

% Jf = jacobian(f,[q0 q1 q2 q3 bWx bWy bWz])
Jh = jacobian(h,[x y z vx vy vz psi d_r])

% matlabFunction(Jf)
% h_func = matlabFunction(h)
H = matlabFunction(Jh)
