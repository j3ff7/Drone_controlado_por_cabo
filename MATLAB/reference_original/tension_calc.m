%% Computes the tether tension in function of T0 (horizontal tether tension
%  component at the bottom) and beta_t (elevation angle at the winch).

clear all
close all
clc

load dat; % dat = [dx(m) dy(m) dz(m) L(m) beta_t(rad) beta_d(rad)]
idx = 8;

rho = 60e-3;    % Linear mass density (Cable 14 AWG pure copper), [kg/m]
g = 9.81;       % Gravity acceleration, [m/s^2]
% In this static simulation, the parameter 'lambda' is numerically computed
% from the displacemnt from the tether's reel to the drone and tether
% length. The calc_tension() function returns 'lambda'.
%T0=1;         % Cable tension, [N] 


for idx=1:size(dat,1)
    dx = dat(idx,1);
    dy = dat(idx,2);
    dz = dat(idx,3);
    Lm = dat(idx,4);
    beta_tm = dat(idx,5);
    beta_dm = dat(idx,6);

    lambda0 = lambda_calc(dx,dy,dz,Lm); %T0/(rho*g); % Constant, [m]
    T0 = lambda0*rho*g;

    Tt(idx) = T0/cos(beta_tm); % Tensao no guincho
    Td(idx) = (Tt(idx) + Lm*rho*g)*cos(0*beta_dm); % Tensao no teto
    
    beta_t(idx) = beta_tm;
    Ty = Lm*rho*g;       Tx = T0;
    beta_d_from_t(idx) = atan2(Ty,Tx);
end

plot(Tt,'r-o'); hold on;
plot(Td,'g-*')
xlabel('Experiment ID');
ylabel('Tension (N)');
grid on;

figure,
plot(rad2deg(beta_t),'g*'); hold on; grid on;
plot(90-rad2deg(beta_d_from_t),'ro');
xlabel('Experiment ID');
ylabel('Elevation angle (rad)');