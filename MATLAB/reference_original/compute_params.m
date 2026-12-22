function [S,alpha_t,beta_t,alpha_d,beta_d] = compute_params(xyz,lambda)

x = xyz(1);
y = xyz(2);
z = xyz(3);

x0 = [0,0];


params = [x y z lambda];
f = @(x0) xyz2betas(x0,params); % function of dummy variable y
beta = fsolve(f,x0);

S = sqrt( 4*lambda^2*sinh( sqrt(x^2 + y^2)/(2*lambda))^2 + z^2 );
alpha_t = atan2(y,x);
beta_t = beta(1);
alpha_d = deg2rad(0);
beta_d = beta(2);

% disp('For Debug Purposes')
% xyz2betas([beta_t(1) beta_d(1)],[x(1) y(1) z(1) lambda])
% rad2deg(beta)
