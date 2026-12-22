function func_view3D(trueXYZ, estXYZ, dr, beta_tm, beta_dm, L, lambda)
% Function to visualize the solution in 3D
% Input: 
%       trueXYZ: % Drone's location wrt to the (0,0,0) (tether's position)
% 


%% Plot setup
% Enable (1)/disable (0) saving file
SAVE_FILE = false; 

% Plot line and font configuration
fs = 12;                % font size
lw = 1.5;               % line width
% Filepath
fp = 'E:\\Dropbox\\Doutorado\\WVU\\Research\\Latex\\tethered_drone\\figs\\';


rho = 60e-3;    % Linear mass density (Cable 14 AWG pure copper), [kg/m]
g = 9.81;       % Gravity acceleration, [m/s^2]
T0 = g*rho*lambda;

% # of points
N = 30; 

% Azimuth angle @ tether
[S,alpha_t,beta_t,alpha_d,beta_d] = compute_params(trueXYZ,lambda);
S = L;
beta_t = beta_tm;
beta_d = beta_dm;

% Radius in cylindric coordinate system: r = sqrt(x^2 + y^2)
% Actually this value doesn't be calculated as below. The only thing needed
% is the radius be larger than sqrt(x^2 + y^2) because the origin of the
% catenary starts before the tether's origin.
rcyl = lambda*asinh(tan(beta_d));

% Computes the height in z-axis
r0 = 0;    z0 = -lambda;    r = linspace(0,rcyl,N);
z = lambda*cosh( (r-r0)/lambda ) + z0;

% Compute drone's position from beta_d
rd = lambda*asinh(tan(beta_d));
zd = lambda*(cosh(rd/lambda) - 1);

% Compute tether's position from beta_t
rt = lambda*asinh(tan(beta_t));
zt = lambda*(cosh(rt/lambda) - 1);

% Compute drone's position from KF
rt_e = dr;                              % Reel
zt_e = lambda*(cosh(dr/lambda) - 1);    % Reel
rd_e = norm([estXYZ(1) estXYZ(2)]) + dr;
zd_e = lambda*(cosh(rt_e/lambda) - 1) + estXYZ(3);

% Horizontal projection
id_t = find(r >= rt,1);
r_xy  = r(id_t:end);
zt_vec = zt*ones(1,length(r_xy));

% Vertical projection
zd_vec = zt:0.1:zd;
rd_vec = r(end)*ones(1,length(zd_vec));
 
figure
plot3(r*cos(alpha_t), r*sin(alpha_t), z, 'k','LineWidth',1.5); hold on;
plot3(r_xy*cos(alpha_t), r_xy*sin(alpha_t), zt_vec, 'k--'); % proj_xy
plot3(rd_vec*cos(alpha_t), rd_vec*sin(alpha_t), zd_vec, 'k--'); % proj_z
plot3(rd*cos(alpha_t), rd*sin(alpha_t), zd, 'p','Color','g','MarkerSize',10,'MarkerFaceColor','#D9FFFF');
plot3(rt*cos(alpha_t), rt*sin(alpha_t), zt, '-o','Color','g','MarkerSize',10,'MarkerFaceColor','#FFFFD9');
plot3(rt_e*cos(alpha_t), rt_e*sin(alpha_t), zt_e, '-s','Color','r','MarkerSize',10,'MarkerFaceColor','#FFFFD9');
plot3(rd_e*cos(alpha_t), rd_e*sin(alpha_t), zd_e, '-v','Color','r','MarkerSize',10,'MarkerFaceColor','#FFFFD9');
% plot3(rt_e, 0, estXYZ(3), '-s','Color','b','MarkerSize',10,'MarkerFaceColor','#FFFFD9');
grid on;
h = xlabel('$$x$$');
set(h,'Interpreter','latex','fontsize',fs);
h = ylabel('$$y$$');
set(h,'Interpreter','latex','fontsize',fs);
h = zlabel('$$z$$');
set(h,'Interpreter','latex','fontsize',fs);
str_title = sprintf('$$(x,y,z)_\\mathrm{d}=(%1.1f,%1.1f,%1.1f),~~~ T_0 = %1.1f \\mathrm{N}$$',trueXYZ(1),trueXYZ(2),trueXYZ(3),T0);
h = title(str_title);
% h = title('$$(x,y,z)_\mathrm{d}=(3,4,10),~~~ T_0 = 2 \mathrm{N}$$');
set(h,'Interpreter','latex','fontsize',fs);
view([-27 30]);
grid on;
% xlim([-5 30]); ylim([-2 30]);
% Set up plot and filepath to save graph
set(gcf, 'Position', [100, 100, 1200, 600]); % [left bottom width height]
if SAVE_FILE  
    filename = sprintf('plot3D.eps');
    filepath = strcat(fp,filename);
    saveas(gcf,filepath,'epsc');
end
