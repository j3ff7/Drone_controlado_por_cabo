% Run directly in MATLAB to visualize all five archived orbit experiments.
addpath(fileparts(mfilename('fullpath')));
plot_rover_orbit_run(["unloaded", "fixed_symmetric", "fixed_asymmetric", ...
    "tangent_symmetric", "tangent_asymmetric"]);
