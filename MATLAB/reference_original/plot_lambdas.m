%% Plot catenaries in function of lambdas

clear all
close all
clc

%% Plot setup
% Enable (1)/disable (0) saving file
SAVE_FILE = false; 
% Plot line and font configuration
fs = 12;                % font size
lw = 1.2;               % line width
% Filepath
fp = 'E:\\Dropbox\\Doutorado\\WVU\\Research\\Latex\\tethered_drone\\figs\\';

rho = 60e-3;    % Linear mass density (Cable 14 AWG pure copper), [kg/m]
g = 9.81;       % Gravity acceleration, [m/s^2]
T0 = 1:10;         % Cable tension, [N] 
var_lambda = T0/(rho*g); % Constant, [m]

% # of points
N = 30; 

% Drone's location wrt to the (0,0,0) (tether's position)
xyzDrone = [3 4 10]';

for i=1:length(var_lambda)
    lambda = var_lambda(i);
    
    % Azimuth angle @ tether
    [S,alpha_t,beta_t,alpha_d,beta_d] = compute_params(xyzDrone,lambda);

    % Radius in cylindric coordinate system: r = sqrt(x^2 + y^2)
    % Actually this value doesn't be calculated as below. The only thing needed
    % is the radius be larger than sqrt(x^2 + y^2) because the origin of the
    % catenary starts before the tether's origin.
    rcyl = lambda*asinh(tan(beta_d));

    % Computes the height in z-axis
    r0 = 0;    z0 = -lambda;    r = linspace(-2,rcyl,N);
    z = lambda*cosh( (r-r0)/lambda ) + z0;

    % Compute drone's position from beta_d
    rd = lambda*asinh(tan(beta_d));
    zd = lambda*(cosh(rd/lambda) - 1);

    % Compute tether's position from beta_t
    rt = lambda*asinh(tan(beta_t));
    zt = lambda*(cosh(rt/lambda) - 1);

    plot(r, z,'LineWidth',lw); hold on;
    plot(rd, zd, 'p','Color','g','MarkerSize',10,'MarkerFaceColor','#D9FFFF');
    plot(rt, zt, '-o','Color','r','MarkerSize',10,'MarkerFaceColor','#FFFFD9');
end
h = xlabel('$$r = \sqrt{x^2 + y^2}$$');
set(h,'Interpreter','latex','fontsize',fs);
h = ylabel('$$z$$');
set(h,'Interpreter','latex','fontsize',fs);
h = ylabel('$$z$$');
set(h,'Interpreter','latex','fontsize',fs);
h = title('$$(x,y,z)_\mathrm{d}=(3,4,10),~~~ T_0 = 1,\ldots,10$$');
set(h,'Interpreter','latex','fontsize',fs);
grid on;
xlim([-5 30]); ylim([-2 30]);
% Set up plot and filepath to save graph
set(gcf, 'Position', [100, 100, 1200, 600]); % [left bottom width height]
if SAVE_FILE  
    filename = sprintf('cat-vs-lambdas.eps');
    filepath = strcat(fp,filename);
    saveas(gcf,filepath,'epsc');
end
