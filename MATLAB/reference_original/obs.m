%% 2D Catenary plot example
% https://observablehq.com/@toja/catenary
close all;
clear all;
clc;

rho = 60e-3;    % Linear mass density (Cable 14 AWG pure copper), [kg/m]
g = 9.81;       % Gravity acceleration, [m/s^2]
T0 = 1;         % Cable tension, [N] 

k = T0/(rho*g); % Constant, [m]

x0 = 0;     % x-axis i.c.
y0 = 0;    % y-axis i.c.

x1=-0.469;     y1=-1;       x2=0.762;     y2=0.959;
b=-0.391;     k=1.961

x = linspace(x1,x2,100);

k = 1/k;
y = k*cosh( (x-b)/k );

lw = 1.1;
plot(x,y,'LineWidth',lw); hold on;
grid on;
legend('catenary');
xlabel('x')
ylabel('z')

% L=2.5
S = k*sinh( (x2 - b)/k ) - k*sinh( (x1 - b)/k )

% these two quantities below should be equal
dy_a = y2 - y1
dy_b = k*cosh( (x2 - b)/k ) -  k*cosh( (x1 - b)/k )
