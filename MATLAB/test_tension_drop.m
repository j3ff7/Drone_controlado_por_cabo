% Plot the archived horizontal proof-mass drop.
matlabDir = fileparts(mfilename('fullpath'));
addpath(matlabDir);
runDir = fullfile(fileparts(matlabDir), 'build', 'tether-tension', 'stage3', 'drop_90');
withAngle = fullfile(fileparts(runDir), 'drop_90_with_angle');
if isfile(fullfile(withAngle, 'upper_angles.csv'))
    runDir = withAngle;
end
plot_tension_drop(runDir);
