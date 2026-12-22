%% 2D Catenary plot example
close all;
clear all;
clc;

N = 1000;
Ts = 1/100;
t = (0:(N-1))*Ts;
x = 3*ones(1,N);
y = 2*ones(1,N);
z = 5 + 0*sin(pi/4*t);


rho = 60e-3;    % Linear mass density (Cable 14 AWG pure copper), [kg/m]
g = 9.81;       % Gravity acceleration, [m/s^2]
T0 = 1;         % Cable tension, [N] 

lambda = T0/(rho*g); % Constant, [m]

x0 = [0,0];

for i=1:N
    params = [x(i) y(i) z(i) lambda];
    f = @(x0) xyz2betas(x0,params); % function of dummy variable y
    beta = fsolve(f,x0);

    S(i) = sqrt( 4*lambda^2*sinh( sqrt(x(i)^2 + y(i)^2)/(2*lambda))^2 + z(i)^2 );
    alpha_t(i) = atan2(y(i),x(i));
    beta_t(i) = beta(1);
    alpha_d(i) = deg2rad(10);
    beta_d(i) = beta(2);
end

measIdeal = [S; alpha_t; beta_t; alpha_d; beta_d];
txyzIdeal = [t; x; y; z];

% %% Inverse calculation
% 
% rt=lambda*asinh(tan(beta_t)); zt=lambda*(cosh(rt/lambda) - 1);  pt = [rt zt]';
% rd=lambda*asinh(tan(beta_d)); zd=lambda*(cosh(rd/lambda) - 1);  pd = [rd zd]';
% r = rd-rt;
% 
% [a0, ax0, ay0] = compute_parameters(pt,pd,S);
% ka = 1/a0;
% ya = catenary(ka, r, ax0, ay0);
% 
% [b0, bx0, by0] = compute_parameters([0 0]',[rd(1)-rt(1),zd(1)-zt(1)]',S(1))
% kb = 1/b0;
% yb = catenary(kb, r, bx0, by0);
% 
% cx0 = 0;    cy0 = -lambda;    % y-axis i.c.
% yc = lambda*cosh( (r-cx0)/lambda ) + cy0;
% 
% figure;
% plot(r,ya,r,yb,r,yc)



figure,
plot(t,x,t,y,t,z);
legend('x','y','z');

figure,
subplot(311)
plot(t,S);
subplot(312)
plot(t,alpha_t,t,alpha_d); legend('\alpha_t','\alpha_d')
subplot(313)
plot(t,beta_t,t,beta_d); legend('\beta_t','\beta_d')

save('z_move_sin','measIdeal','txyzIdeal')

disp('Result must be really small')
xyz2betas([beta_t(1) beta_d(1)],[x(1) y(1) z(1) lambda])
rad2deg(beta)
