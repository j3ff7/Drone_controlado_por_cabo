%% Version 6 - "delta r" as the 8th state

clc
clear all
close all

% Enable (1)/disable (0) saving file
SAVE_FILE = false; 

% Filepath
% Windows
%fp = 'E:\\Dropbox\\Doutorado\\WVU\\Research\\Latex\\tethered_drone\\figs\\';
% Linux
%fp = 'media\\lima\\Dados\\Dropbox\\Doutorado\\WVU\\Research\\Latex\\tethered_drone\\figs\\';
fp = [pwd '/figs/'];



%% Measured parameters (3D relative localization + tether length)
load dat2; % dat = [dx(m) dy(m) dz(m) L(m) beta_t(rad) beta_d(rad)]
idx = 1;

dx = dat(idx,1);
dy = dat(idx,2);
dz = dat(idx,3);
Lm = dat(idx,4);
alpha_tm = dat(idx,5);
alpha_dm = dat(idx,6);
beta_tm = dat(idx,7);
beta_dm = dat(idx,8);
T0 = dat(idx,9);

lambda = T0/(rho*g);    % 'rho' and 'g' are retrieved from 'dat2.mat' file

Ts = 1/100; % Sampling rate

N = 100;

%% Simulated data
time = Ts*(0:(N-1));
x_true = dx*ones(1,length(time));
y_true = dy*ones(1,length(time));
z_true = dz*ones(1,length(time));
vx_true = [0 diff(x_true)/Ts];
vy_true = [0 diff(y_true)/Ts];
vz_true = [0 diff(z_true)/Ts];


% Relative drone's position (wrt to tether system)
xyzDrone = [x_true; y_true; z_true];

[accel velang] = imu_sim(time,xyzDrone);

alpha_t_true = alpha_tm*ones(1,length(time));
alpha_d_true = alpha_dm*ones(1,length(time));
psi_r_true = alpha_t_true + alpha_d_true;
beta_t_true = beta_tm*ones(1,length(time));
beta_d_true = beta_dm*ones(1,length(time));
S = Lm*ones(1,length(time));


%% Kalman Filter

% Jacobian of h(x)
jH = @(d_r,lambda,x,y,z)reshape([lambda.*x.*sinh(sqrt(x.^2+y.^2)./(lambda.*2.0)).*cosh(sqrt(x.^2+y.^2)./(lambda.*2.0)).*1.0./sqrt(x.^2+y.^2).*1.0./sqrt(lambda.^2.*sinh(sqrt(x.^2+y.^2)./(lambda.*2.0)).^2.*4.0+z.^2).*2.0,-(imag(x)+real(y))./((imag(x)+real(y)).^2+(imag(y)-real(x)).^2),0.0,(imag(x)+real(y))./((imag(x)+real(y)).^2+(imag(y)-real(x)).^2),(x.*cosh((d_r+sqrt(x.^2+y.^2))./lambda).*1.0./sqrt(x.^2+y.^2))./(lambda.*(sinh((d_r+sqrt(x.^2+y.^2))./lambda).^2+1.0)),lambda.*y.*sinh(sqrt(x.^2+y.^2)./(lambda.*2.0)).*cosh(sqrt(x.^2+y.^2)./(lambda.*2.0)).*1.0./sqrt(x.^2+y.^2).*1.0./sqrt(lambda.^2.*sinh(sqrt(x.^2+y.^2)./(lambda.*2.0)).^2.*4.0+z.^2).*2.0,-(imag(y)-real(x))./((imag(x)+real(y)).^2+(imag(y)-real(x)).^2),0.0,(imag(y)-real(x))./((imag(x)+real(y)).^2+(imag(y)-real(x)).^2),(y.*cosh((d_r+sqrt(x.^2+y.^2))./lambda).*1.0./sqrt(x.^2+y.^2))./(lambda.*(sinh((d_r+sqrt(x.^2+y.^2))./lambda).^2+1.0)),z.*1.0./sqrt(lambda.^2.*sinh(sqrt(x.^2+y.^2)./(lambda.*2.0)).^2.*4.0+z.^2),0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,cosh(d_r./lambda)./(lambda.*(sinh(d_r./lambda).^2+1.0)),0.0,cosh((d_r+sqrt(x.^2+y.^2))./lambda)./(lambda.*(sinh((d_r+sqrt(x.^2+y.^2))./lambda).^2+1.0))],[5,8]);


% Initializes the states
% x=[x, y, z, vx, vy, vz, psi_r, delta_r]
x = [1 1 1 0 0 0 0 0]';

ns = length(x); % # of states
nm = 5;         % # of measurements

%% initiallize uncertainty
% assume nominal is up to 1000 meters off, ms for bias and micro-second for
% drift
pos0 = [2 2 2].^2; 
vel0 = [0.3 0.3 0.3].^2;
psi0 = (pi)^2;
d_r0 = 1^2;

% ---
P=diag([pos0,vel0,psi0,d_r0]);

%% process noise
% our model is really good for user position because we no the user is
% static, sum uncertainty in clock model tho
% Initializes process covariance matrix, Qo (n,n)
nAxy = 290*9.81e-6;% {x,y}-axis noise density (ADXL345), [ug/sqrt(Hz)]
nAz  = 430*9.81e-6;%     z-axis noise density (ADXL345), [ug/sqrt(Hz)]
Q11 = 0.2;            % Uncertainty in x, [m]
Q22 = 0.2;            % Uncertainty in y, [m]
Q33 = 0.2;            % Uncertainty in z, [m]
Q44 = 1.0;%nAxy^2/Ts;	% Uncertainty in vx, [m/s]
Q55 = 1.0;%nAxy^2/Ts;	% Uncertainty in vy, [m/s]
Q66 = 1.2;%900*nAz^2/Ts;   % Uncertainty in vz, [m/s]
Q77 = deg2rad(1);   % Uncertainty in psi_r, [rad]
Q88 = 0.5;          % Uncertainty in delta_r, [m]
% ---
Q=diag([Q11^2, Q22^2, Q33^2, Q44^2, Q55^2, Q66^2, Q77^2, Q88^2]);

%% form meaurement error covariance ( could do elevation dependent weighting here)
R11 = 0.01;         % Uncertainty in tether length (Lt), [m]
R22 = deg2rad(0.1); % Uncertainty in tether azimuth angle(alpha_t), [rad]
R33 = deg2rad(3); % Uncertainty in tether elevation angle (beta_t), [rad]
R44 = deg2rad(0.1); % Uncertainty in drone azimuth angle (alpha_d), [rad]
R55 = deg2rad(3); % Uncertainty in  drone elevation angle (beta_d), [rad]

R = diag([R11^2, R22^2, R33^2, R44^2, R55^2]);


%% State transition matrix

A = eye(ns);        % Identity 9x9
A(1,4) = Ts;        % x = Ts*vx
A(2,5) = Ts;        % y = Ts*vy
A(3,6) = Ts;        % z = Ts*vz

B = zeros(8,6);     % Zero matrix
B(1,1) = (Ts^2)/2;  % dx = (Ts^2)*ax
B(2,2) = (Ts^2)/2;  % dy = (Ts^2)*ay
B(3,3) = (Ts^2)/2;  % dz = (Ts^2)*az
B(4,1) = Ts;        % dvx = Ts*ax
B(5,2) = Ts;        % dvy = Ts*ay
B(6,3) = Ts;        % dvz = Ts*az

Phi = A;

%% Input vector (accelerometer + gyrometer)
%a = zeros(3,N);
%w = zeros(3,N);
u = [accel;velang];

%% Noise
r = randn(1,N); % 
nLt = R11*(r - mean(r))/100; % N(mu=0,std=R11)
r = randn(1,N); % 
nAlpha_t = R22*(r - mean(r))/100; % N(mu=0,std=R22)
r = randn(1,N); % 
nAlpha_d = R44*(r - mean(r))/100; % N(mu=0,std=R44)
r = randn(1,N); % 
nBeta_t = R33*(r - mean(r))/100; % N(mu=0,std=R33)
r = randn(1,N); % 
nBeta_d = R55*(r - mean(r))/100; % N(mu=0,std=R55)

%% Add noise to the synthetic data

Lt = S + nLt;
alpha_t = alpha_t_true + nAlpha_t;
beta_t = beta_t_true + nBeta_t;
alpha_d = alpha_d_true + nAlpha_d;
beta_d = beta_d_true + nBeta_d;

for i=1:(N)   
    
    %% Kalman Filter
    %% step #1 predict state
    x=Phi*x + B*u(:,i);
    %% step #2 predict error-covarince
    P=Phi*P*Phi'+Q;
     
    % Compute jacobian of h(x) = H
    H = jH(x(8),lambda,x(1),x(2),x(3));
    
    %% step #3 compute Kalman Gain
    K=P*H'*pinv(H*P*H' + R);
    
    %% step #4 update state
    z = [Lt(i) alpha_t(i) beta_t(i) alpha_d(i) beta_d(i)]';
    
    
    % y = H*x;
    y = h2(lambda,x);
    x = x + K*(z - y);
    
    % Innovation vector
    inn(:,i) = z - y;
        
    %% step # 5 update measurment error covariance
    P = (eye(ns) - K*H)*P;
    
    pos(:,i) = [x(1);x(2);x(3)];
    vel(:,i) = [x(4);x(5);x(6)];
    psi(i) = x(7);
    beta_hat(i) = atan(x(3)/norm([x(1) x(2)]) );
    delta_r(i) = x(8);
    vecP(:,i) = sqrt(diag(P));
    
    % Compute the geometrical parameters 'beta' and 'L'
    beta_true(i) = atan2(z_true(i),norm([x_true(i) y_true(i)]));
    L(i) = norm([x_true(i) y_true(i) z_true(i)]);
    
    lbd(i) = Lt(i)/(tan(beta_d(i))*cos(beta_t(i)) - sin(beta_t(i)));
    %lambda = lbd(i);
    
end

%% 0) Plots for non-iteractive estimation - XYZ
fs = 12;                % font size
lw = 1.1;               % line width

%% 4) Plots for error estimation in ENU - LLS + Tropo + Dual-Freq Iono-Free
% (a) ENU positioning estimation error: estENU - truthENU
figure, subplot(2,2,[1,2]); %subplot(131);
plot(time, x_true,'k','LineWidth',lw); hold on;
plot(time, y_true,'r','LineWidth',lw);
plot(time, z_true,'g','LineWidth',lw);
plot(time, pos(1,:),'k.','LineWidth',lw); hold on;
plot(time, pos(2,:),'r.','LineWidth',lw);
plot(time, pos(3,:),'g.','LineWidth',lw);
h = title('$$\mathrm{Simulated ~truth ~position}$$'); 
set(h,'Interpreter','latex','fontsize',fs);
h = ylabel('$$\mathrm{Position}~(\mathrm{m})$$');
set(h,'Interpreter','latex','fontsize',fs);
set(get(gca,'ylabel'),'rotation',90);
h = xlabel('$$\mathrm{Time}~(\mathrm{s})$$'); 
set(h,'Interpreter','latex','fontsize',fs);
h = legend({'$$x_{true}$$','$$y_{true}$$','$$z_{true}$$',...
            '$$x_{est}$$','$$y_{est}$$','$$z_{est}$$'},'Orientation','horizontal');
set(h,'Interpreter','latex','fontsize',fs);
grid on;
% ylim([min([x_true y_true z_true]) 1.5*max([x_true y_true z_true])]);

% % Set up plot and filepath to save graph
% set(gcf, 'Position', [100, 100, 1200, 600]); % [left bottom width height]
% if SAVE_FILE  
%     filename = sprintf('position-abs.eps');
%     filepath = strcat(fp,filename);
%     saveas(gcf,filepath,'epsc');
% end

subplot(2,2,3);
plot(time, x_true - pos(1,:),'k-','LineWidth',lw); hold on;
plot(time, y_true - pos(2,:),'r--','LineWidth',lw); 
plot(time, z_true - pos(3,:),'g-.','LineWidth',lw); 
h = title('$$\mathrm{Position ~error}$$'); 
set(h,'Interpreter','latex','fontsize',fs);
h = ylabel('$$\mathrm{Error}~(\mathrm{m})$$');
set(h,'Interpreter','latex','fontsize',fs);
set(get(gca,'ylabel'),'rotation',90);
h = xlabel('$$\mathrm{Time}~(\mathrm{s})$$'); 
set(h,'Interpreter','latex','fontsize',fs);
h = legend({'$$e_x$$','$$e_y$$','$$e_z$$'},'Orientation','horizontal');
set(h,'Interpreter','latex','fontsize',fs);
grid on;
% % Set up plot and filepath to save graph
% set(gcf, 'Position', [100, 100, 1200, 600]); % [left bottom width height]
% if SAVE_FILE  
%     filename = sprintf('position-errors.eps');
%     filepath = strcat(fp,filename);
%     saveas(gcf,filepath,'epsc');
% end


% ---
subplot(2,2,4);
plot(time, vx_true - vel(1,:),'k-','LineWidth',lw); hold on;
plot(time, vy_true - vel(2,:),'r--','LineWidth',lw); 
plot(time, vz_true - vel(3,:),'g-.','LineWidth',lw); 
h = title('$$\mathrm{Velocity ~error}$$'); 
set(h,'Interpreter','latex','fontsize',fs);
h = ylabel('$$\mathrm{Error}~(\mathrm{m/s})$$');
set(h,'Interpreter','latex','fontsize',fs);
set(get(gca,'ylabel'),'rotation',90);
h = xlabel('$$\mathrm{Time}~(\mathrm{s})$$'); 
set(h,'Interpreter','latex','fontsize',fs);
h = legend({'$$v_x$$','$$v_y$$','$$v_z$$'} ,'Orientation','horizontal');
set(h,'Interpreter','latex','fontsize',fs);
grid on;
% Set up plot and filepath to save graph
set(gcf, 'Position', [100, 100, 1200, 600]); % [left bottom width height]
if SAVE_FILE  
    filename = sprintf('posTrue-errPos-errVel.eps');
    filepath = strcat(fp,filename);
    saveas(gcf,filepath,'epsc');
end
dst = norm([dx dy dz]);

err_x = x_true - pos(1,:);
err_y = y_true - pos(2,:);
err_z = z_true - pos(3,:);
zz = 30;
err_x = err_x(zz:end);
err_y = err_y(zz:end);
err_z = err_z(zz:end);

abs_err_x = abs(mean((err_x)));
abs_err_y = abs(mean((err_y)));
abs_err_z = abs(mean((err_z)));
abs_err_3D = norm([abs_err_x abs_err_y abs_err_z]);
% Percentual error
abs_perr_x = 100*(abs_err_x/dst);
abs_perr_y = 100*(abs_err_y/dst);
abs_perr_z = 100*(abs_err_z/dst);
abs_perr_3D = 100*(abs_err_3D/dst);

rms_err_x = sqrt((err_x*err_x')/length(err_x));
rms_err_y = sqrt((err_y*err_y')/length(err_y));
rms_err_z = sqrt((err_z*err_z')/length(err_z));
rms_err_3D = norm([rms_err_x rms_err_y rms_err_z]);
% Percentual error
rms_perr_x = 100*(rms_err_x/dst);
rms_perr_y = 100*(rms_err_y/dst);
rms_perr_z = 100*(rms_err_z/dst);
rms_perr_3D = 100*(rms_err_3D/dst);

std_err_x = std(err_x);
std_err_y = std(err_y);
std_err_z = std(err_z);
std_err_3D = norm([std_err_x std_err_y std_err_z]);
% Percentual error
std_perr_x = 100*(std_err_x/dst);
std_perr_y = 100*(std_err_y/dst);
std_perr_z = 100*(std_err_z/dst);
std_perr_3D = 100*(std_err_3D/dst);

fprintf('===================================================================\n');
fprintf('TEST # %d \t\t\t | dx \t\t dy \t\t dz \t | 3D \n',idx);
fprintf('-------------------------------------------------------------------\n');
fprintf('RMS error (cm) \t\t | %1.2f \t %1.2f \t\t %1.2f \t | %1.2f \n',100*rms_err_x, 100*rms_err_y, 100*rms_err_z, 100*rms_err_3D );
fprintf('Mean error (cm) \t | %1.2f \t %1.2f \t\t %1.2f \t | %1.2f \n',100*abs_err_x, 100*abs_err_y, 100*abs_err_z, 100*abs_err_3D );
fprintf('Std Dev error (cm) \t | %1.2f \t %1.2f \t\t %1.2f \t | %1.2f \n',100*std_err_x, 100*std_err_y, 100*std_err_z, 100*std_err_3D );
fprintf('-------------------------------------------------------------------\n');
fprintf('RMS error (%%) \t\t | %1.2f \t %1.2f \t\t %1.2f \t | %1.2f \n',rms_perr_x, rms_perr_y, rms_perr_z, rms_perr_3D );
fprintf('Mean error (%%) \t\t | %1.2f \t %1.2f \t\t %1.2f \t | %1.2f \n',abs_perr_x, abs_perr_y, abs_perr_z, abs_perr_3D );
fprintf('Std Dev error (%%) \t | %1.2f \t %1.2f \t\t %1.2f \t | %1.2f \n',std_perr_x, std_perr_y, std_perr_z, std_perr_3D );
fprintf('===================================================================\n');