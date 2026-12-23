function summary = plot_tether_shape_validation(csvFile, L, outputDir, window, label, showPlots)
%PLOT_TETHER_SHAPE_VALIDATION Compare recorded world vertices to an ideal cable.
% Supports static samples.csv and the optional rover/X500 geometry.csv.
% window is [start end] in the CSV sim_s clock (not wall time or mission time).
% Vertex 0 is segment_1's origin; vertex N is tether_tip. The rod origins
% coincide with cable joints in these generated models, not with rod centres.
% Errors compare equal nominal material coordinates s=i*L/N, not nearest points.
arguments
    csvFile (1,1) string
    L (1,1) double {mustBePositive, mustBeFinite}
    outputDir (1,1) string
    window (1,2) double = [-Inf Inf]
    label (1,1) string = "Tether geometry"
    showPlots (1,1) logical = usejava('desktop')
end
assert(window(2) >= window(1), 'Invalid time window.');
d = readtable(csvFile);
required = ["sim_s","vertex","x_m","y_m","z_m"];
assert(all(ismember(required, string(d.Properties.VariableNames))), 'Missing vertex fields.');
d = sortrows(d(d.sim_s >= window(1) & d.sim_s <= window(2), :), {'sim_s','vertex'});
assert(~isempty(d), 'No geometry samples in requested window.');
[times, ~, group] = unique(d.sim_s);
N = max(d.vertex);
assert(N >= 2 && N == floor(N), 'Need at least two links.');
s = (0:N)' * L/N;
nt = numel(times);
actual = nan(N+1, 3, nt);
ideal = actual;
observedAngles = nan(nt,4);
theoryAngles = observedAngles;
secantAngles = observedAngles;
valid = false(nt,1);
lengthError = nan(nt,1);
for k = 1:nt
    rows = d(group == k,:);
    if height(rows) ~= N+1 || ~isequal(rows.vertex, (0:N)')
        continue
    end
    p = rows{:,{'x_m','y_m','z_m'}};
    if any(~isfinite(p), 'all')
        continue
    end
    actual(:,:,k) = p;
    [ref, tangent, state] = tether_catenary_profile(p(1,:), p(end,:), L, s);
    if state ~= "valid"
        continue
    end
    valid(k) = true;
    ideal(:,:,k) = ref;
    observedAngles(k,:) = [angles(p(2,:)-p(1,:)), angles(p(end-1,:)-p(end,:))];
    theoryAngles(k,:) = [angles(tangent(1,:)), angles(tangent(2,:))];
    secantAngles(k,:) = [angles(ref(2,:)-ref(1,:)), angles(ref(end-1,:)-ref(end,:))];
    lengthError(k) = max(abs(vecnorm(diff(p),2,2) - L/N));
end
assert(any(valid), 'No complete samples admitting a finite catenary.');
residual = actual - ideal;
errorNorm = reshape(vecnorm(residual,2,2), N+1, nt);
frameRms = sqrt(mean(errorNorm.^2,1))';
frameMax = max(errorNorm,[],1)';
angleError = observedAngles - theoryAngles;
angleError(:,[1 3]) = wrapDeg(angleError(:,[1 3]));
secantError = observedAngles - secantAngles;
secantError(:,[1 3]) = wrapDeg(secantError(:,[1 3]));
if ~isfolder(outputDir), mkdir(outputDir); end
writetable(table(times,valid,frameRms,frameMax,lengthError, ...
    'VariableNames',{'sim_s','valid','rms_m','max_m','max_link_length_error_m'}), ...
    fullfile(outputDir,'shape_time.csv'));
[node, frame] = ndgrid(1:N+1, 1:nt);
xyzError = reshape(permute(residual,[1 3 2]),[],3);
writetable(table(times(frame(:)),node(:)-1,s(node(:)),xyzError(:,1),xyzError(:,2), ...
    xyzError(:,3),errorNorm(:), 'VariableNames', ...
    {'sim_s','vertex','s_m','dx_m','dy_m','dz_m','error_3d_m'}), ...
    fullfile(outputDir,'shape_errors.csv'));
angleData = [times,observedAngles,theoryAngles,angleError,secantAngles,secantError];
names = "sim_s";
for prefix = ["measured","tangent","tangent_error","secant","secant_error"]
    names = [names,prefix + "_" + ["first_az_deg","first_el_deg","last_az_deg","last_el_deg"]]; %#ok<AGROW>
end
writetable(array2table(angleData,'VariableNames',cellstr(names)),fullfile(outputDir,'shape_angles.csv'));
summary = struct('source',csvFile,'label',label,'length_m',L,'links',N, ...
    'window_sim_s',[times(1),times(end)],'samples',nt,'valid_samples',sum(valid), ...
    'rejected_samples',sum(~valid),'shape_rms_m',sqrt(mean(errorNorm(:,valid).^2,'all')), ...
    'shape_max_m',max(errorNorm(:,valid),[],'all'), ...
    'max_link_length_error_m',max(lengthError(valid)), ...
    'angle_tangent_rms_deg',sqrt(mean(angleError(valid,:).^2,1,'omitnan')), ...
    'angle_secant_rms_deg',sqrt(mean(secantError(valid,:).^2,1,'omitnan')));
fid = fopen(fullfile(outputDir,'shape_summary.json'),'w');
cleanup = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',jsonencode(summary,PrettyPrint=true));
clear cleanup

% Four actual snapshots, paired with endpoint-only analytic references.
indices = find(valid);
snap = unique(indices(round(linspace(1,numel(indices),min(4,numel(indices))))));
colors = lines(numel(snap));
fig = figure('Color','white','Visible','off','Position',[50 50 1150 780]);
layout = tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
title(layout,label,'Interpreter','none');
ax3 = nexttile(layout); hold(ax3,'on');
ax2 = nexttile(layout); hold(ax2,'on');
for j = 1:numel(snap)
    k = snap(j); p = actual(:,:,k);
    ref = tether_catenary_profile(p(1,:),p(end,:),L,linspace(0,L,301)');
    name = sprintf('t = %.1f s',times(k)-times(1));
    plot3(ax3,p(:,1),p(:,2),p(:,3),'.-','Color',colors(j,:), 'DisplayName',name);
    plot3(ax3,ref(:,1),ref(:,2),ref(:,3),'--','Color',colors(j,:), 'HandleVisibility','off');
    bearing = p(end,1:2)-p(1,1:2); bearing = bearing/norm(bearing);
    plot(ax2,(p(:,1:2)-p(1,1:2))*bearing',p(:,3),'.-','Color',colors(j,:),'DisplayName',name);
    plot(ax2,(ref(:,1:2)-p(1,1:2))*bearing',ref(:,3),'--','Color',colors(j,:),'HandleVisibility','off');
end
view(ax3,35,25); axis(ax3,'equal'); grid(ax3,'on');
xlabel(ax3,'World X (m)'); ylabel(ax3,'World Y (m)'); zlabel(ax3,'World Z (m)');
title(ax3,'Solid: recorded vertices; dashed: catenary');
legend(ax3,'Location','best');
axis(ax2,'equal'); grid(ax2,'on'); xlabel(ax2,'Chord-horizontal coordinate (m)');
ylabel(ax2,'World Z (m)'); title(ax2,'Projection into each endpoint vertical plane');
ax = nexttile(layout);
if nt > 1
    surf(ax,(times-times(1))',s/L,zeros(N+1,nt),1000*errorNorm,'EdgeColor','none');
    view(ax,2); axis(ax,'tight'); cb=colorbar(ax); cb.Label.String='3D residual (mm)';
else
    plot(ax,s/L,1000*errorNorm(:,1));
end
xlabel(ax,'Time from first selected sample (s)'); ylabel(ax,'Material coordinate s/L');
title(ax,'Pointwise distance at equal arc length');
ax = nexttile(layout);
plot(ax,times-times(1),1000*frameRms,times-times(1),1000*frameMax);
grid(ax,'on'); xlabel(ax,'Time from first selected sample (s)'); ylabel(ax,'Shape residual (mm)');
legend(ax,'Spatial RMS','Spatial maximum','Location','best');
exportgraphics(fig,fullfile(outputDir,'shape_comparison.pdf'),'ContentType','vector');
exportgraphics(fig,fullfile(outputDir,'shape_comparison.png'),'Resolution',180);
if showPlots, fig.Visible='on'; else, close(fig); end

fig = figure('Color','white','Visible','off','Position',[50 50 1050 780]);
layout = tiledlayout(fig,4,2,'TileSpacing','compact','Padding','compact');
title(layout,label + ": geometric endpoint directions (world frame)",'Interpreter','none');
channels = ["First azimuth","First elevation","Last azimuth","Last elevation"];
for c = 1:4
    pred = theoryAngles(:,c); obs = observedAngles(:,c); sec = secantAngles(:,c);
    if mod(c,2) == 1
        pred(valid) = rad2deg(unwrap(deg2rad(pred(valid))));
        obs = pred + angleError(:,c); sec = obs - secantError(:,c);
    end
    ax = nexttile(layout);
    plot(ax,times-times(1),obs,times-times(1),pred,'--',times-times(1),sec,':');
    title(ax,channels(c)); ylabel(ax,'Angle (deg)'); grid(ax,'on');
    if c == 1, legend(ax,'Pose span','Ideal tangent','Ideal one-link secant','Location','best'); end
    ax = nexttile(layout);
    plot(ax,times-times(1),angleError(:,c),times-times(1),secantError(:,c));
    yline(ax,0,':','HandleVisibility','off'); grid(ax,'on'); ylabel(ax,'Measured - ideal (deg)');
    if c == 1, legend(ax,'vs. tangent','vs. secant','Location','best'); end
end
xlabel(layout,'Time from first selected sample (s)');
exportgraphics(fig,fullfile(outputDir,'shape_angles.pdf'),'ContentType','vector');
exportgraphics(fig,fullfile(outputDir,'shape_angles.png'),'Resolution',180);
if showPlots, fig.Visible='on'; else, close(fig); end
disp(summary)
end

function value = angles(v)
h = hypot(v(1),v(2));
az = atan2d(v(2),v(1));
if h < 1e-9, az = NaN; end
value = [az atan2d(-v(3),h)];
end

function value = wrapDeg(value)
value = mod(value+180,360)-180;
end
