%% Static Experimental Data #2 Tension Measurements (w/ hanging scale)

clear all;
close all
clc

LB2KG = 0.453592;       % Conversion factor: lb -> kg
g = 9.81;               % Gravity, [m/s^2]

alpha_t = deg2rad(45);  % Azimuth angle at tether reel
at = alpha_t;           % Shortened for table entry

alpha_d = deg2rad(0);   % Azimuth angle at drone side            >>>ZERO<<<
ad = alpha_d;           % Shortened for table entry


dz = 2.615;         % Vertical displacement (from the ceiling to the reel)

dr1 = 3.00;           	% Horizontal displacement on Test #1(a~c)
dr2 = 2.40;             % Horizontal displacement on Test #2(a~c)
dr3 = 1.80;             % Horizontal displacement on Test #3(a~c)
dr4 = 1.20;             % Horizontal displacement on Test #4(a~c)

dx1 = dr1*cos(alpha_t); % Displacement on x-axis Test #1(a~c)
dx2 = dr2*cos(alpha_t); % Displacement on x-axis Test #2(a~c)
dx3 = dr3*cos(alpha_t); % Displacement on x-axis Test #3(a~c)
dx4 = dr4*cos(alpha_t); % Displacement on x-axis Test #4(a~c)

dy1 = dr1*sin(alpha_t); % Displacement on y-axis Test #1(a~c)
dy2 = dr2*sin(alpha_t); % Displacement on y-axis Test #2(a~c)
dy3 = dr3*sin(alpha_t); % Displacement on y-axis Test #3(a~c)
dy4 = dr4*sin(alpha_t); % Displacement on y-axis Test #4(a~c)

% Tension measure in pounds, [lb]
T_lb = [0.62 0.69 0.78 0.53 0.57 0.68 0.47 0.53 0.62 0.43 0.46 0.65]';
% Tension in Newtons, [N]
T_N = T_lb*(LB2KG*g);


m_lb = 1.36;        % Total tether mass, [lb]
Ltotal = 10.210;    % Total tether length, [m]

% Linear mass density (Cable 14 AWG pure copper), [kg/m]
rho = (m_lb*LB2KG)/(Ltotal);

% Linear density computed for the height of the ceiling, [kg/m]
rho_dz = (0.38*LB2KG)/(dz);

%            [m  m  m  m rad     rad     deg    deg]
% data_deg = [dx dy dz L alpha_t alpha_d beta_t beta_d]
data_deg = [dx1 dy1 dz 4.185 at ad 3.66 61.50; ...      % Test 1.a  1
            dx1 dy1 dz 4.108 at ad 10.87 59.05; ...     % Test 1.b  2
            dx1 dy1 dz 4.035 at ad 18.65 57.32; ...     % Test 1.c  3
            dx2 dy2 dz 3.764 at ad 11.00 68.56; ...     % Test 2.a  4
            dx2 dy2 dz 3.694 at ad 17.46 66.30; ...     % Test 2.b  5   >>>CHECK<<<
            dx2 dy2 dz 3.604 at ad 24.90 63.50; ...     % Test 2.c  6
            dx3 dy3 dz 3.343 at ad 10.10 73.21; ...     % Test 3.a  7
            dx3 dy3 dz 3.256 at ad 25.92 72.53; ...     % Test 3.b  8
            dx3 dy3 dz 3.220 at ad 33.14 70.30; ...     % Test 3.c  9
            dx4 dy4 dz 2.962 at ad 28.63 80.54; ...     % Test 4.a  10
            dx4 dy4 dz 2.925 at ad 34.16 78.60; ...     % Test 4.b  11
            dx4 dy4 dz 2.863 at ad 53.25 75.00];        % Test 4.c  12

% Computed purely from measurements ( T0 = T*cos(beta_d) )
T0 = T_N.*cos(deg2rad(data_deg(:,8)));

%       [m  m  m  m   rad     rad    rad    rad   N ]
% dat = [dx dy dz L alpha_t alpha_d beta_t beta_d T0]
dat = [data_deg T0];

dat(:,7:8) = deg2rad(dat(:,7:8));

save('dat2','dat','rho','g')







% %% Checking tension values
% Lm = dat(:,4);
% 
% % Computed from measured tension T_N and tether length L
% T0_T_L = sqrt(T_N.^2 - rho*g.*Lm);
% 
% % Computed from the 3D location (dx,dy,dz) and tether length L
% dx = dat(:,1);     dy = dat(:,2);     dz = dat(:,3);
% 
% for k=1:12
%     lambda0(k) = lambda_calc(dx(k),dy(k),dz(k),Lm(k)); %T0/(rho*g); % Constant, [m]
%     T0_XYZ_L(k,1) = lambda0(k)*g*rho;
% end
% plot(T0_T_L,'ro'); hold on; grid on;
% plot(T0_XYZ_L,'b*');
% plot(T0,'g+');
% legend('T,L','xyz,L','T,beta_d');