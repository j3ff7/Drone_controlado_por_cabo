function plot_rover_orbit_run(cases)
%PLOT_ROVER_ORBIT_RUN Plot one or more recorded rover orbit runs.
matlabDir = fileparts(mfilename('fullpath'));
campaign = fullfile(fileparts(matlabDir), 'results', 'rover-campaign');
showPlots = usejava('desktop');
for caseName = cases
    runDir = fullfile(campaign, caseName);
    motion = readtable(fullfile(runDir, "motion.csv"));
    assert(any(motion.progress_deg >= 360), 'Incomplete orbit: %s.', caseName);
    outDir = fullfile(runDir, "matlab");
    if ~isfolder(outDir)
        mkdir(outDir);
    end
    plot_rover_orbit_tracking(fullfile(runDir, "motion.csv"), ...
        fullfile(outDir, "orbit.pdf"), 2.30, showPlots);
    if caseName ~= "unloaded"
        evaluate_rover_tether(fullfile(runDir, "measurements.csv"), outDir, true, showPlots);
    end
end
end
