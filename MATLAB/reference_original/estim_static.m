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
% tmp = [pwd '/test.mat']
fp = [pwd '/figs/'];



%% Measured parameters (3D relative localization + tether length)
load dat2; % dat = [dx(m) dy(m) dz(m) L(m) beta_t(rad) beta_d(rad)]

fprintf('===================================================================\n');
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

    %% 1) Static Position Estimation
    % This estimation occurs for just one time-step
    rd = lambda*asinh(tan( beta_dm ));      % Delta rd
    zd = lambda*(cosh(rd/lambda) - 1 );     % Delta zd

    rt = lambda*asinh(tan( beta_tm ));      % Delta rd
    zt = lambda*(cosh(rt/lambda) - 1 );     % Delta zd

    dr_static = rd - rt;                    % Delta r

    dx_static(idx) = dr_static*cos( alpha_tm );     % Delta x
    dy_static(idx) = dr_static*sin( alpha_tm );     % Delta y
    dz_static(idx) = zd - rt;                       % Delta z
    
    err_x = dx - dx_static(idx);
    err_y = dy - dy_static(idx);
    err_z = dz - dz_static(idx);
    
    
    % Errors :: absolute
    abs_err_x = (mean((err_x)));
    abs_err_y = (mean((err_y)));
    abs_err_z = (mean((err_z)));
    abs_err_3D = norm([abs_err_x abs_err_y abs_err_z]);
    % Percentual error
    dst = norm([dx dy dz]);
    abs_perr_x = 100*(abs_err_x/dst);
    abs_perr_y = 100*(abs_err_y/dst);
    abs_perr_z = 100*(abs_err_z/dst);
    abs_perr_3D = 100*(abs_err_3D/dst);
    
    % Print results
    fprintf('TEST # %d \t\t\t | dx \t\t dy \t\t dz \t | 3D \n',idx);
    fprintf('-------------------------------------------------------------------\n');
    fprintf('Mean error (cm) \t | %1.2f \t %1.2f \t\t %1.2f \t | %1.2f \n',100*abs_err_x, 100*abs_err_y, 100*abs_err_z, 100*abs_err_3D );
    fprintf('-------------------------------------------------------------------\n');
    fprintf('Mean error (%%) \t\t | %1.2f \t %1.2f \t\t %1.2f \t | %1.2f \n',abs_perr_x, abs_perr_y, abs_perr_z, abs_perr_3D );
    fprintf('===================================================================\n');
    
    err_sta_X(idx) = err_x;
    err_sta_Y(idx) = err_y;
    err_sta_Z(idx) = err_z;
    err_sta_3D(idx) = norm([err_x err_y err_z]);
    
    perr_sta_X(idx) = 100*(err_x/dst);
    perr_sta_Y(idx) = 100*(err_y/dst);
    perr_sta_Z(idx) = 100*(err_z/dst);
    perr_sta_3D(idx) = 100*(norm([err_x err_y err_z])/dst);
    
end
pos_sta = [dx_static; dy_static; dz_static];
err_sta = [err_sta_X; err_sta_Y; err_sta_Z; err_sta_3D];
perr_sta = [perr_sta_X; perr_sta_Y; perr_sta_Z; perr_sta_3D];

save('error_static','pos_sta','err_sta','perr_sta');

plot(err_sta_X,'ro'); hold on; grid on;
plot(err_sta_Y,'g*');
plot(err_sta_Z,'b+');



