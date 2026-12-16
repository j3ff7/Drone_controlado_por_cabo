% Run directly in MATLAB to reproduce the Test 1 plots and summary.
matlabDir = fileparts(mfilename('fullpath'));
addpath(matlabDir);
runDir = fullfile(fileparts(matlabDir), 'results', 'rover-campaign', 'near_taut');
[comparison, plateaus, phases, bins] = evaluate_rover_near_taut(runDir);
