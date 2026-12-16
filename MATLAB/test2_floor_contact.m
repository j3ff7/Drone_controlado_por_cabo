% Run directly in MATLAB to reproduce the Test 2 plots and summary.
matlabDir = fileparts(mfilename('fullpath'));
addpath(matlabDir);
runDir = fullfile(fileparts(matlabDir), 'results', 'rover-campaign', 'floor_contact');
plateaus = evaluate_rover_floor_contact(runDir);
