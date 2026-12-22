%% Version used to generate boxplots

clc
clear all
close all

% Enable (1)/disable (0) saving file
SAVE_FILE = true; 

% Filepath
% Windows
%fp = 'E:\\Dropbox\\Doutorado\\WVU\\Research\\Latex\\tethered_drone\\figs\\';
% Linux
%fp = 'media\\lima\\Dados\\Dropbox\\Doutorado\\WVU\\Research\\Latex\\tethered_drone\\figs\\';
fp = [pwd '/figs/'];

% Jacobian of h(x)
jH = @(d_r,lambda,x,y,z)reshape([lambda.*x.*sinh(sqrt(x.^2+y.^2)./(lambda.*2.0)).*cosh(sqrt(x.^2+y.^2)./(lambda.*2.0)).*1.0./sqrt(x.^2+y.^2).*1.0./sqrt(lambda.^2.*sinh(sqrt(x.^2+y.^2)./(lambda.*2.0)).^2.*4.0+z.^2).*2.0,-(imag(x)+real(y))./((imag(x)+real(y)).^2+(imag(y)-real(x)).^2),0.0,(imag(x)+real(y))./((imag(x)+real(y)).^2+(imag(y)-real(x)).^2),(x.*cosh((d_r+sqrt(x.^2+y.^2))./lambda).*1.0./sqrt(x.^2+y.^2))./(lambda.*(sinh((d_r+sqrt(x.^2+y.^2))./lambda).^2+1.0)),lambda.*y.*sinh(sqrt(x.^2+y.^2)./(lambda.*2.0)).*cosh(sqrt(x.^2+y.^2)./(lambda.*2.0)).*1.0./sqrt(x.^2+y.^2).*1.0./sqrt(lambda.^2.*sinh(sqrt(x.^2+y.^2)./(lambda.*2.0)).^2.*4.0+z.^2).*2.0,-(imag(y)-real(x))./((imag(x)+real(y)).^2+(imag(y)-real(x)).^2),0.0,(imag(y)-real(x))./((imag(x)+real(y)).^2+(imag(y)-real(x)).^2),(y.*cosh((d_r+sqrt(x.^2+y.^2))./lambda).*1.0./sqrt(x.^2+y.^2))./(lambda.*(sinh((d_r+sqrt(x.^2+y.^2))./lambda).^2+1.0)),z.*1.0./sqrt(lambda.^2.*sinh(sqrt(x.^2+y.^2)./(lambda.*2.0)).^2.*4.0+z.^2),0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,cosh(d_r./lambda)./(lambda.*(sinh(d_r./lambda).^2+1.0)),0.0,cosh((d_r+sqrt(x.^2+y.^2))./lambda)./(lambda.*(sinh((d_r+sqrt(x.^2+y.^2))./lambda).^2+1.0))],[5,8]);


%% Measured parameters (3D relative localization + tether length)
load dat2; % dat = [dx(m) dy(m) dz(m) L(m) beta_t(rad) beta_d(rad)]
load error_static; % Saved in the script ''

for idx = 1:size(dat,1)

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
    nLt = R11*(r - mean(r))/10; % N(mu=0,std=R11)
    r = randn(1,N); % 
    nAlpha_t = R22*(r - mean(r))/100; % N(mu=0,std=R22)
    r = randn(1,N); % 
    nAlpha_d = R44*(r - mean(r))/2; % N(mu=0,std=R44)
    r = randn(1,N); % 
    nBeta_t = R33*(r - mean(r))/10; % N(mu=0,std=R33)
    r = randn(1,N); % 
    nBeta_d = R55*(r - mean(r))/10; % N(mu=0,std=R55)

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
    dst = norm([dx dy dz]);
    
    err_x = x_true - pos(1,:);
    err_y = y_true - pos(2,:);
    err_z = z_true - pos(3,:);
    zz = 30;
    err_x = err_x(zz:end);
    err_y = err_y(zz:end);
    err_z = err_z(zz:end);
    err_3D = sqrt(err_x.^2 + err_y.^2 + err_z.^2);

    % Recording the average estimated coordinates
    xest(idx) = mean(pos(1,zz:end));
    yest(idx) = mean(pos(2,zz:end));
    zest(idx) = mean(pos(3,zz:end));
    
    
    abs_err_x = abs(mean((err_x)));
    abs_err_y = abs(mean((err_y)));
    abs_err_z = abs(mean((err_z)));
    abs_err_3D = norm([abs_err_x abs_err_y abs_err_z]);
    % Percentual error
    abs_perr_x = 100*(abs_err_x/dst);
    abs_perr_y = 100*(abs_err_y/dst);
    abs_perr_z = 100*(abs_err_z/dst);
    abs_perr_3D = 100*(abs_err_3D/dst);

    rms_err_x(idx,1) = sqrt((err_x*err_x')/length(err_x));
    rms_err_y(idx,1) = sqrt((err_y*err_y')/length(err_y));
    rms_err_z(idx,1) = sqrt((err_z*err_z')/length(err_z));
    rms_err_3D(idx,1) = norm([rms_err_x(idx) rms_err_y(idx) rms_err_z(idx)]);
    % Percentual error
    rms_perr_x(idx,1) = 100*(rms_err_x(idx)/dst);
    rms_perr_y(idx,1) = 100*(rms_err_y(idx)/dst);
    rms_perr_z(idx,1) = 100*(rms_err_z(idx)/dst);
    rms_perr_3D(idx,1) = 100*(rms_err_3D(idx)/dst);

    std_err_x = std(err_x);
    std_err_y = std(err_y);
    std_err_z = std(err_z);
    std_err_3D = norm([std_err_x std_err_y std_err_z]);
    % Percentual error
    std_perr_x = 100*(std_err_x/dst);
    std_perr_y = 100*(std_err_y/dst);
    std_perr_z = 100*(std_err_z/dst);
    std_perr_3D = 100*(std_err_3D/dst);
    
%     errX(idx,:) = [abs_err_x rms_err_x std_err_x abs_perr_x rms_perr_x std_perr_x];
%     errY(idx,:) = [abs_err_y rms_err_y std_err_y abs_perr_y rms_perr_y std_perr_y];
%     errZ(idx,:) = [abs_err_z rms_err_z std_err_z abs_perr_z rms_perr_z std_perr_z];
%     err3D(idx,:) = [abs_err_3D rms_err_3D std_err_3D abs_perr_3D rms_perr_3D std_perr_3D];

    % Absolute error
    err_simX(:,idx) = err_x';
    err_simY(:,idx) = err_y';
    err_simZ(:,idx) = err_z';
    err_sim3D(:,idx) = err_3D';
    % Percentual error
    perr_simX(:,idx) = 100*abs(err_x'/dst);
    perr_simY(:,idx) = 100*abs(err_y'/dst);
    perr_simZ(:,idx) = 100*abs(err_z'/dst);
    perr_sim3D(:,idx) = 100*(err_3D'/dst);
    
    % Method Comparison: Static Eqn vs. EKF 
    perr_overallX(idx) = 100*((err_sta(1,idx)-mean(err_x))/abs(mean(err_x)));
    perr_overallY(idx) = 100*((err_sta(2,idx)-mean(err_y))/abs(mean(err_y)));
    perr_overallZ(idx) = 100*((err_sta(3,idx)-mean(err_z))/abs(mean(err_z)));
    perr_overall3D(idx) = 100*((err_sta(4,idx)-mean(err_3D))/abs(mean(err_3D)));
    err_overall3D(idx) = (err_sta(4,idx)-mean(err_3D));

    fprintf('============================================================================================================\n');
    fprintf('TEST #%d \t\t| dx(mm) \t dy(mm) \t dz(mm) \t| 3D(mm) \t| dx(%%) \t dy(%%) \t dz(%%) \t| 3D(%%) \n',idx);
    fprintf('------------------------------------------------------------------------------------------------------------\n');
    %fprintf('RMS error \t\t | %1.2f \t %1.2f \t\t %1.2f \t | %1.2f \t| %1.2f \t %1.2f \t\t %1.2f \t | %1.2f\n',100*rms_err_x, 100*rms_err_y, 100*rms_err_z, 100*rms_err_3D );
    fprintf('Mean error M1 \t| %1.2f \t\t %1.2f \t\t %1.2f \t\t| %1.2f \t| %1.2f \t\t %1.2f \t\t %1.2f \t | %1.2f\n',1000*abs_err_x, 1000*abs_err_y, 1000*abs_err_z, 1000*abs_err_3D, abs_perr_x, abs_perr_y, abs_perr_z, abs_perr_3D );
    %fprintf('Std Dev error \t| %1.2f \t\t %1.2f \t\t %1.2f \t\t| %1.2f \t\t| %1.2f \t\t %1.2f \t\t %1.2f \t | %1.2f \n',100*std_err_x, 100*std_err_y, 100*std_err_z, 100*std_err_3D,std_perr_x, std_perr_y, std_perr_z, std_perr_3D );
    fprintf('------------------------------------------------------------------------------------------------------------\n');
    %fprintf('RMS error (%%) \t\t | %1.2f \t %1.2f \t\t %1.2f \t | %1.2f \n',rms_perr_x, rms_perr_y, rms_perr_z, rms_perr_3D );
    fprintf('Mean error M2 \t| %1.2f \t\t %1.2f \t\t %1.2f \t\t| %1.2f \t| %1.2f \t\t %1.2f \t\t %1.2f \t | %1.2f \n',1000*err_sta(1,idx), 1000*err_sta(2,idx), 1000*err_sta(3,idx), 1000*err_sta(4,idx),perr_sta(1,idx), perr_sta(2,idx), perr_sta(3,idx), perr_sta(4,idx));
    %fprintf('Std Dev error (%%) \t | %1.2f \t %1.2f \t\t %1.2f \t | %1.2f \n',std_perr_x, std_perr_y, std_perr_z, std_perr_3D );
    %fprintf('===================================================================\n');

end
% load error_static;
mean_overall_error = mean(err_overall3D);
perr_overall_error = mean(perr_sim3D) - perr_sta(4,:);

% Error in m
mean_sta_m = mean(err_sta')
mean_sim_m = mean([mean(err_simX)' mean(err_simY)' mean(err_simZ)' mean(err_sim3D)'])

% Percent error
meanp_sta = mean(perr_sta')
meanp_sim = mean([mean(perr_simX)' mean(perr_simY)' mean(perr_simZ)' mean(perr_sim3D)'])

%%
% RMSE in m
rmse_sta_mm = 1000*mean(err_sta')
rmse_sim_mm = 1000*mean([rms_err_x rms_err_y rms_err_z rms_err_3D])

% RMSE in percent
rmsep_sta = mean(perr_sta');
rmsep_sim = mean([rms_perr_x rms_perr_y rms_perr_z rms_perr_3D]);

perfmc = 100*abs((rmse_sim_mm - rmse_sta_mm)./rmse_sim_mm);

% fprintf('============================================================================================================\n');
% fprintf('Average  \t\t| dx(cm) \t dy(cm) \t dz(cm) \t| 3D(cm) \t| dx(%%) \t dy(%%) \t dz(%%) \t| 3D(%%) \n');
% fprintf('------------------------------------------------------------------------------------------------------------\n');
% fprintf('Mean error M1 \t| %1.2f \t\t %1.2f \t\t %1.2f \t\t| %1.2f \t| %1.2f \t\t %1.2f \t\t %1.2f \t | %1.2f\n',0*abs_err_x, 0*abs_err_y, 0*abs_err_z, 100*abs_err_3D, abs_perr_x, abs_perr_y, abs_perr_z, abs_perr_3D );
% fprintf('------------------------------------------------------------------------------------------------------------\n');
% fprintf('Mean error M2 \t| %1.2f \t\t %1.2f \t\t %1.2f \t\t| %1.2f \t| %1.2f \t\t %1.2f \t\t %1.2f \t | %1.2f \n',100*err_sta(1,idx), 100*err_sta(2,idx), 100*err_sta(3,idx), 100*err_sta(4,idx),perr_sta(1,idx), perr_sta(2,idx), perr_sta(3,idx), perr_sta(4,idx));
% fprintf('===================================================================\n');


% % Method Comparison: Static Eqn vs. EKF 
% perr_overallX = 100*((err_sta(1,:)-mean(err_simX))./mean(err_simX));
% perr_overallY = 100*((err_sta(2,:)-mean(err_simY))./mean(err_simY));
% perr_overallZ = 100*((err_sta(3,:)-mean(err_simZ))./mean(err_simZ));
% perr_overall3D = 100*((err_sta(4,:)-mean(err_sim3D))./mean(err_sim3D));

%% 0) Plots for non-iteractive estimation - XYZ
fs = 14;                % font size
lw = 1.1;               % line width

%% 4) Plots for error estimation in ENU - LLS + Tropo + Dual-Freq Iono-Free
% (a) ENU positioning estimation error: estENU - truthENU
figure, subplot(311)

plot(mean(perr_simX),'b*'); grid on; hold on;
plot(perr_sta(1,:),'ko');

h = title('$$\mathrm{Percentual ~Localization ~Error}$$'); 
set(h,'Interpreter','latex','fontsize',fs);
h = ylabel('$$\mathrm{\Delta \{x, y\} }$$');
set(h,'Interpreter','latex','fontsize',fs);
set(get(gca,'ylabel'),'rotation',90);
h = legend({'Simulation', 'Static'},'Orientation','horizontal');

subplot(312)
plot(mean(perr_simZ),'b*'); grid on; hold on;
plot(perr_sta(3,:),'ko');
h = ylabel('$$\mathrm{\Delta z}$$');
set(h,'Interpreter','latex','fontsize',fs);
subplot(313)
plot(mean(perr_sim3D),'b*'); grid on; hold on;
plot(perr_sta(4,:),'ko');
h = ylabel('$$\mathrm{3D ~Error}$$');
set(h,'Interpreter','latex','fontsize',fs);


h = xlabel('$$\mathrm{Test ~ID}$$'); 
set(h,'Interpreter','latex','fontsize',fs);

grid on;

% Set up plot and filepath to save graph
set(gcf, 'Position', [100, 100, 1200, 600]); % [left bottom width height]
if SAVE_FILE  
    filename = sprintf('percentual-error.eps');
    filepath = strcat(fp,filename);
    saveas(gcf,filepath,'epsc');
end

xlim([0.5 12.5]);

%% Trying other possibilities of plotting
xf = 2.2;
figure,
% x-z plane
dr = sqrt(dat(:,1).^2 + dat(:,2).^2);               % True r
pos_r = sqrt(pos_sta(1,:).^2 + pos_sta(2,:).^2);    % Catenary r
rest = sqrt(xest.^2 + yest.^2);                     % EKF r
% Split data by sub-tests T1{A,B,C}
test1 = [[dr(1); dat(1,3)], [pos_r(1:3); pos_sta(3,1:3)], [rest(1:3); zest(1:3)]];
test2 = [[dr(4); dat(4,3)], [pos_r(4:6); pos_sta(3,4:6)], [rest(4:6); zest(4:6)]];
test3 = [[dr(7); dat(7,3)], [pos_r(7:9); pos_sta(3,7:9)], [rest(7:9); zest(7:9)]];
test4 = [[dr(10); dat(10,3)], [pos_r(10:12); pos_sta(3,10:12)], [rest(10:12); zest(10:12)]];
% TEST #1
plot(test1(1,1),test1(2,1),'ko'); hold on; grid on;   % True position
plot(test1(1,2:4),test1(2,2:4),'k+');   % Position from cat. eqn. (M1)
plot(test1(1,5:7),test1(2,5:7),'k*');   % Position from EKF (M2)
% TEST #2
plot(test2(1,1),test2(2,1),'ro'); hold on; grid on;   % True position
plot(test2(1,2:4),test2(2,2:4),'r+');   % Position from cat. eqn. (M1)
plot(test2(1,5:7),test2(2,5:7),'r*');   % Position from EKF (M2)
% TEST #3
plot(test3(1,1),test3(2,1),'bo'); hold on; grid on;   % True position
plot(test3(1,2:4),test3(2,2:4),'b+');   % Position from cat. eqn. (M1)
plot(test3(1,5:7),test3(2,5:7),'b*');   % Position from EKF (M2)
% TEST #4
plot(test4(1,1),test4(2,1),'mo'); hold on; grid on;   % True position
plot(test4(1,2:4),test4(2,2:4),'m+');   % Position from cat. eqn. (M1)
plot(test4(1,5:7),test4(2,5:7),'m*');   % Position from EKF (M2)
axis([0.8 3.2 0.8 3.2]);

% plot(dr,dat(:,3),'go'); hold on; grid on;   % True position
% plot(pos_r,pos_sta(3,:),'r+');              % Position from cat. eqn. (M1)
% plot(rest,zest,'b*');                       % Position from EKF (M2)


h = legend({'True position', 'Catenary eqs.', 'EKF'},'Orientation','vertical','Location','southwest');
set(h,'Interpreter','latex','fontsize',fs);
%
h = title('$$rz-\mathrm{plane} ~(\mathrm{side ~view})$$'); 
set(h,'Interpreter','latex','fontsize',fs);
%
h = ylabel('$$\Delta z ~(\mathrm{m})$$');
set(h,'Interpreter','latex','fontsize',fs);
set(get(gca,'ylabel'),'rotation',90);
%
h = xlabel('$$\Delta r ~(\mathrm{m})$$');
set(h,'Interpreter','latex','fontsize',fs);
set(gcf, 'Position', [50, 50, 600, 600]); % [left bottom width height]
if SAVE_FILE  
    filename = sprintf('rz-plane.eps');
    filepath = strcat(fp,filename);
    saveas(gcf,filepath,'epsc');
end

% figure, subplot(2,2,[1,2])                      % 3D
% plot3(dat(:,1),dat(:,2),dat(:,3),'go'); hold on; grid on; % True position
% plot3(xest,yest,zest,'b*');                           % Position from EKF
% plot3(pos_sta(1,:),pos_sta(2,:),pos_sta(3,:),'r+');           % Position from cat. eqn.
% xlabel('x'); ylabel('y'); zlabel('z');
% subplot(223)                            % x-y plane
% plot(dat(:,1),dat(:,2),'go'); hold on; grid on; % True position
% plot(xest,yest,'b*');                           % Position from EKF
% plot(pos_sta(1,:),pos_sta(2,:),'r+');           % Position from cat. eqn.
% axis equal
% xlabel('x'); ylabel('y');
% subplot(224)                                    % x-z plane
% plot(dat(:,1),dat(:,3),'go'); hold on; grid on; % True position
% plot(xest,zest,'b*');                           % Position from EKF
% plot(pos_sta(1,:),pos_sta(3,:),'r+');           % Position from cat. eqn.
% xlabel('x'); ylabel('z');
% axis equal



% save('error_sim_static','errX','errY','errZ');
