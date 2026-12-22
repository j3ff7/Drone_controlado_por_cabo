clear all
close all

jH = @(lambda,x,y,z)reshape([lambda.*x.*sinh(sqrt(x.^2+y.^2)./(lambda.*2.0)).*cosh(sqrt(x.^2+y.^2)./(lambda.*2.0)).*1.0./sqrt(x.^2+y.^2).*1.0./sqrt(lambda.^2.*sinh(sqrt(x.^2+y.^2)./(lambda.*2.0)).^2.*4.0+z.^2).*2.0,-(imag(x)+real(y))./((imag(x)+real(y)).^2+(imag(y)-real(x)).^2),((real(sqrt(x.^2+y.^2))-imag(z)).^2.*(imag(x.*1.0./sqrt(x.^2+y.^2))./(real(sqrt(x.^2+y.^2))-imag(z))-real(x.*1.0./sqrt(x.^2+y.^2)).*1.0./(real(sqrt(x.^2+y.^2))-imag(z)).^2.*(imag(sqrt(x.^2+y.^2))+real(z))))./((imag(sqrt(x.^2+y.^2))+real(z)).^2+(real(sqrt(x.^2+y.^2))-imag(z)).^2),(imag(x)+real(y))./((imag(x)+real(y)).^2+(imag(y)-real(x)).^2),((real(sqrt(x.^2+y.^2))-imag(z)).^2.*(imag(x.*1.0./sqrt(x.^2+y.^2))./(real(sqrt(x.^2+y.^2))-imag(z))-real(x.*1.0./sqrt(x.^2+y.^2)).*1.0./(real(sqrt(x.^2+y.^2))-imag(z)).^2.*(imag(sqrt(x.^2+y.^2))+real(z))))./((imag(sqrt(x.^2+y.^2))+real(z)).^2+(real(sqrt(x.^2+y.^2))-imag(z)).^2),lambda.*y.*sinh(sqrt(x.^2+y.^2)./(lambda.*2.0)).*cosh(sqrt(x.^2+y.^2)./(lambda.*2.0)).*1.0./sqrt(x.^2+y.^2).*1.0./sqrt(lambda.^2.*sinh(sqrt(x.^2+y.^2)./(lambda.*2.0)).^2.*4.0+z.^2).*2.0,-(imag(y)-real(x))./((imag(x)+real(y)).^2+(imag(y)-real(x)).^2),((real(sqrt(x.^2+y.^2))-imag(z)).^2.*(imag(y.*1.0./sqrt(x.^2+y.^2))./(real(sqrt(x.^2+y.^2))-imag(z))-real(y.*1.0./sqrt(x.^2+y.^2)).*1.0./(real(sqrt(x.^2+y.^2))-imag(z)).^2.*(imag(sqrt(x.^2+y.^2))+real(z))))./((imag(sqrt(x.^2+y.^2))+real(z)).^2+(real(sqrt(x.^2+y.^2))-imag(z)).^2),(imag(y)-real(x))./((imag(x)+real(y)).^2+(imag(y)-real(x)).^2),((real(sqrt(x.^2+y.^2))-imag(z)).^2.*(imag(y.*1.0./sqrt(x.^2+y.^2))./(real(sqrt(x.^2+y.^2))-imag(z))-real(y.*1.0./sqrt(x.^2+y.^2)).*1.0./(real(sqrt(x.^2+y.^2))-imag(z)).^2.*(imag(sqrt(x.^2+y.^2))+real(z))))./((imag(sqrt(x.^2+y.^2))+real(z)).^2+(real(sqrt(x.^2+y.^2))-imag(z)).^2),z.*1.0./sqrt(lambda.^2.*sinh(sqrt(x.^2+y.^2)./(lambda.*2.0)).^2.*4.0+z.^2),0.0,(real(sqrt(x.^2+y.^2))-imag(z))./((imag(sqrt(x.^2+y.^2))+real(z)).^2+(real(sqrt(x.^2+y.^2))-imag(z)).^2),0.0,(real(sqrt(x.^2+y.^2))-imag(z))./((imag(sqrt(x.^2+y.^2))+real(z)).^2+(real(sqrt(x.^2+y.^2))-imag(z)).^2),0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,0.0,0.0,0.0,1.0],[5,9]);

rho = 60e-3;    % Linear mass density (Cable 14 AWG pure copper), [kg/m]
g = 9.81;       % Gravity acceleration, [m/s^2]
T0 = 2;         % Cable tension, [N] 
lambda = T0/(rho*g); % Constant, [m]

xyz_true = [3 4 5];

[S, ...
 alpha_t_sim, ...
 beta_t_sim, ...
 alpha_d_sim, ...
 beta_d_sim] = compute_params(xyz_true,lambda);

y_sim = [S, alpha_t_sim, beta_t_sim, alpha_d_sim,  beta_d_sim]';

X = zeros(9,1);
X(1:3) = xyz_true;

y = h(lambda,X);

error = y - y_sim

