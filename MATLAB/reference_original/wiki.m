%% 2D Catenary plot example
close all;
clear all;
clc;

x = linspace(0,5,100);

rho = 60e-3;    % Linear mass density (Cable 14 AWG pure copper), [kg/m]
g = 9.81;       % Gravity acceleration, [m/s^2]
T0 = 1;         % Cable tension, [N] 

k = T0/(rho*g); % Constant, [m]

x0 = 0;     % x-axis i.c.
y0 = -k;    % y-axis i.c.

y = k*cosh(x/k + x0) + y0;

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
tan_theta = Ly/Lx;
Lx_b = k*asinh(tan_theta);  % x-coord. in catenary for theta (b: between)
Ly_b = k*cosh(Lx_b/k) - k;  % y-coord. in catenary for theta (b: between)

lw = 1.1;
plot(x,y,'LineWidth',lw); hold on;
plot(Lx_t,Ly_t,'ro');
plot(Lx_d,Ly_d,'g^');
plot(Lx_b,Ly_b,'k*');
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

Scomp = sqrt( (2*k*sinh( Lx/(2*k) ))^2 + Ly^2)

errS = Scomp - Sr