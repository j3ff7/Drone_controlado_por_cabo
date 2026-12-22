clear all;
close all
clc;

rho = 60e-3;    % Linear mass density (Cable 14 AWG pure copper), [kg/m]
g = 9.81;       % Gravity acceleration, [m/s^2]

dr = 3.00;
dz = (3.04 - 0.16 - 0.11);
L = 4.29;

x0 = [5]; 

dx = dr;    dy = 0; 

params = [dx,dy,dz,L];
f = @(x0) tension_func(x0,params); % function of dummy variable y
lambda = fsolve(f,x0)
T0 = lambda*rho*g         % Cable tension, [N] 


r = linspace(0,5,100);
z = lambda*(cosh(r/lambda) - 1);

rt = 0.5621;%0.9559;                           % Horiz. displacement @ reel's origin (computed in the KF)
zt = lambda*(cosh(rt/lambda) - 1);     % Height @ reel's origin

plot(r,z); grid on; hold on;
plot(rt,zt,'ko');
plot(rt + dr, zt + dz,'r*');