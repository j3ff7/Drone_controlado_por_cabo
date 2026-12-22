%% 2D Catenary plot example
close all;
clear all;
clc;

x = linspace(0,5,100);

rho = 60e-3;    % Linear mass density (Cable 14 AWG pure copper), [kg/m]
g = 9.81;       % Gravity acceleration, [m/s^2]
T0 = 1;         % Cable tension, [N] 

k = T0/(rho*g); % Constant, [m]

alpha_t_true = deg2rad(20); % True azimuth angle @ tether

% Condition based on the symmetrical. The tether is tied at the origin, ie 
% int the lowest point of the catenary where (dy/dx = 0).
x0 = 0;     % x-axis i.c.
y0 = -k;    % y-axis i.c.

y = k*cosh( (x-x0)/k ) + y0;

%% Simulation for tether elevation angle measurement
% Take two (x,y) coordinate points to compute the tangent at that point.
% Actually, this angle will be measured.

i = find(x > 2,1); % Tether around ~(xt,yt) = (1.99, 1.31)

tan_theta_t = (y(i) - y(i-1))/(x(i) - x(i-1));
Lx_t = k*asinh(tan_theta_t);
Ly_t = k*cosh(Lx_t/k) - k;

%% Simulation for drone elevation angle measurement
% Take two (x,y) coordinate points to compute the tangent at that point.
% Actually, this angle will be measured.
% This angle must be compensated by using the drone's attitude

% Drone around ~(xd,yd) = (4.96, 14.23)
tan_theta_d = (y(end) - y(end-1))/(x(end) - x(end-1)); 
Lx_d = k*asinh(tan_theta_d);
Ly_d = k*cosh(Lx_d/k) - k;

% Computing the theta angle between the two points (t,d)
Lx = Lx_d - Lx_t; % delta x = r = 2.98 
Ly = Ly_d - Ly_t; % delta y = z = 12.91
L = sqrt(Lx^2 + Ly^2);
tan_theta = Ly/Lx;
Lx_b = k*asinh(tan_theta);  % x-coord. in catenary for theta (b: between)
Ly_b = k*cosh(Lx_b/k) - k;  % y-coord. in catenary for theta (b: between)

%% Ideal localization with origin @ tether postion
x_ideal = Lx*cos(alpha_t_true);
y_ideal = Lx*sin(alpha_t_true);
z_ideal = Ly;

%% Inverse calculation
pt = [Lx_t Ly_t]';
pd = [Lx_d Ly_d]';

S = 13.3480;
[a, x_0, y_0] = compute_parameters(pt,pd,S)
[a1, x_1, y_1] = compute_parameters([0 0]',[Lx,Ly]',S)

ka = 1/a;
ka1 = 1/a1;

y_ = catenary(ka, x, x_0, y_0);
y_1 = catenary(ka1, x, x_1, y_1);
%---

lw = 1.1;
plot(x,y,'LineWidth',lw); hold on;
plot(Lx_t,Ly_t,'ro');
plot(Lx_d,Ly_d,'g^');
plot(Lx_b,Ly_b,'k*');
plot(x,y_,'m');
plot(x,y_1,'c');
grid on;
legend('catenary','tether','drone');
xlabel('x')
ylabel('z')

Sx = k*sinh(Lx/k)       % Arc length of Lx  = Lx_d - Lx_t
St = k*sinh(Lx_t/k)     % Arc length of Lx_t
Sd = k*sinh(Lx_d/k)     % Arc length of Lx_d
Sr = Sd - St            % Actual arc length
theta_t = rad2deg(atan(tan_theta_t))
theta_d = rad2deg(atan(tan_theta_d))
theta = rad2deg(atan(tan_theta))

x0 = [0,0];
params = [x_ideal y_ideal z_ideal k];
f = @(x0) xyz2betas(x0,params); % function of dummy variable y
beta = fsolve(f,x0)

% fun = @nlsolver;
% sol = fsolve(fun,x0);
% beta_t_sol = sol(1)
% beta_d_sol = sol(2)

atan(tan_theta_t)
atan(tan_theta_d)
