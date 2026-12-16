% Run directly in MATLAB to open the recorded Test 3 plots.
matlabDir = fileparts(mfilename('fullpath'));
addpath(matlabDir);
runDir = fullfile(fileparts(matlabDir), 'results', 'rover-campaign', 'ellipse');
metrics = evaluate_rover_ellipse(runDir);
