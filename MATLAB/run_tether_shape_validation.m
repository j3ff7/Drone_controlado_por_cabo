function results = run_tether_shape_validation(outputRoot, showPlots)
%RUN_TETHER_SHAPE_VALIDATION Link-position vs catenary check for all cases.
% Runs plot_tether_shape_validation on the reference captures of the
% validation guide (static, rover fixed/orbit, X500 hover/orbit) and writes
% one folder per case plus shape_validation_summary.csv under outputRoot.
%
%   addpath('MATLAB'); run_tether_shape_validation("results/shape_validation", false)
%
% Windows are in the sim_s clock of each CSV. Rover: motion.csv starts at
% 8 s, so [0 8] has fixed endpoints. X500: sim_s = sim_time - 3.496 s; the
% localization orbit (phases.json) spans 30.2-83.6 s, hover at 1.55 m before.
arguments
    outputRoot (1,1) string = "results/shape_validation"
    showPlots (1,1) logical = usejava('desktop')
end
root = fileparts(fileparts(mfilename('fullpath')));
rover = fullfile(root,'results','validation_geometry_20261223_rover','n30_fixed_symmetric','geometry.csv');
roverAsym = fullfile(root,'results','validation_geometry_20261223_rover_asymmetric','n32_fixed_asymmetric','geometry.csv');
x500 = fullfile(root,'results','validation_geometry_20261223_x500','n30','capture','geometry.csv');
static = fullfile(root,'results','static_catenary_link_sweep','n30_r1','samples.csv');

cases = {
    % name                 csv        L     window       label
    "static_n30",          static,    2.40, [30 40],     "Static catenary, 30 links, fixed endpoints"
    "rover_sym_fixed",     rover,     2.40, [2 8],       "Rover symmetric, 30 links, fixed endpoints"
    "rover_sym_orbit",     rover,     2.40, [8 110],     "Rover symmetric, 30 links, orbit"
    "rover_asym_orbit",    roverAsym, 2.56, [8 110],     "Rover asymmetric, 32 links, orbit"
    "x500_hover",          x500,      2.40, [28 30.1],   "X500 ball, 30 links, hover 1.55 m"
    "x500_orbit",          x500,      2.40, [30.2 83.5], "X500 ball, 30 links, localization orbit"
    };
if ~startsWith(outputRoot,"/"), outputRoot = fullfile(root,outputRoot); end
rows = cell(size(cases,1),9);
for k = 1:size(cases,1)
    [name,csvFile,L,window,label] = cases{k,:};
    s = plot_tether_shape_validation(csvFile,L,fullfile(outputRoot,name),window,label,showPlots);
    results.(name) = s;
    rows(k,:) = {name, s.links, s.valid_samples, 1e3*s.shape_rms_m, 1e3*s.shape_max_m, ...
        1e3*s.max_link_length_error_m, s.angle_tangent_rms_deg(2), s.angle_tangent_rms_deg(4), ...
        max(s.angle_tangent_rms_deg([1 3]))};
    fprintf('%-18s N=%2d  shape RMS %6.1f mm  max %6.1f mm  el RMS first/last %.2f/%.2f deg\n', ...
        name, s.links, rows{k,4}, rows{k,5}, rows{k,7}, rows{k,8});
end
t = cell2table(rows,'VariableNames',{'case','links','samples','shape_rms_mm','shape_max_mm', ...
    'link_length_err_mm','first_el_rms_deg','last_el_rms_deg','az_rms_max_deg'});
writetable(t,fullfile(outputRoot,'shape_validation_summary.csv'));
end
