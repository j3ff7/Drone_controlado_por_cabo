close all
clear all
clc


dx = 3.0;
dy = 0.0;
dz = (3.04 - 0.16 - 0.11);
Lm = 4.17;  % Tether length
beta_tm = deg2rad(15.5);
beta_dm = deg2rad(64.4);
lambda = lambda_calc(dx,dy,dz,Lm)
N = 50;

% Measured radius
rm = norm([dx dy]);

% Radius in cylindric coordinate system: r = sqrt(x^2 + y^2)
rcyl = lambda*asinh(tan(beta_dm));

% Computes the height in z-axis
r0 = 0;    z0 = -lambda;    r = linspace(0,rcyl,N);
z = lambda*cosh( (r-r0)/lambda ) + z0;

% Compute drone's position from beta_d
rd = lambda*asinh(tan(beta_dm));
zd = lambda*(cosh(rd/lambda) - 1);

% Compute tether's position from beta_t
rt = lambda*asinh(tan(beta_tm));
zt = lambda*(cosh(rt/lambda) - 1);

% Compute drone's position from KF
rt_e = rt;                              % Reel
zt_e = lambda*(cosh(rt_e/lambda) - 1);    % Reel
rd_e = norm([dx dy]) + rt_e;
zd_e = lambda*(cosh(rt_e/lambda) - 1) + dz;

plot(r,z,'k'); grid on; hold on;
plot(rt,zt,'ro',rd,zd,'ro');
plot(rt_e,zt_e,'g*',rd_e,zd_e,'g*');
xlabel('r'); ylabel('z');

n1 = norm([rt-rd zt-zd])
ne = norm([rt_e-rd_e zt_e-zd_e])