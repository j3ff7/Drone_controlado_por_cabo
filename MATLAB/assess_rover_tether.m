% Run this script to inspect the existing single-orbit dataset interactively.
root = fileparts(fileparts(mfilename('fullpath')));
csvPath = fullfile(root, 'build/rover-tether-assessment/measurements.csv');
outputDir = fullfile(root, 'build/rover-tether-assessment/matlab');
drawPlots = true;
showPlots = usejava('desktop');
[comparison, summary, fig] = evaluate_rover_tether(csvPath, outputDir, drawPlots, showPlots);
