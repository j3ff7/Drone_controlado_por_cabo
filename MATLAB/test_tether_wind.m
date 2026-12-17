% Open plots for the recorded cable-only wind experiment.
matlabDir = fileparts(mfilename('fullpath'));
addpath(matlabDir);
runDir = fullfile(fileparts(matlabDir), 'build', 'tether-tension', 'wind_cable_only');
plot_tether_wind(runDir);
