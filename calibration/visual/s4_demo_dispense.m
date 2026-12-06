function job = s4_demo_dispense(S, A, models)
%S4_DEMO_DISPENSE  Visual simulation of a real task: dispense into the 3x3 vial rack.
%   For each vial the tool goes to a travel height, descends, dispenses and lifts.
%   Joint targets come from inverse kinematics of
%     (1) the NOMINAL model           and   (2) the calibrated POE-P-GMM model,
%   are executed by the firmware-equivalent closed-loop stepper controller
%   (s4_ctrl_simulate, includes backlash/friction/gravity), and land on the
%   simulated REAL robot. Shows where the nozzle actually ends up for each vial.

R = S.R; J = S.J; CT = S.CT; V = S.V;
root = fileparts(fileparts(mfilename('fullpath')));
mdlSet = {models{1}, models{5}};
labels = {'Nominal model', 'POE-P-GMM (calibrated)'};
col = {[0.85 0.20 0.15], [0.10 0.65 0.25]};
C9 = s4_vial_centers(J); order = setdiff(1:9, J.skip); nv = numel(order);

%% ---------------- plan + control simulation for both models ----------------
runs = cell(1, 2);
for m = 1:2
    WP = zeros(1, 4); dwell = []; rD = zeros(1, nv);
    for i = 1:nv
        c = C9(:, order(i));
        qT = s4_ik(mdlSet{m}, R, [c; J.travelZ], J.yaw);
        qD = s4_ik(mdlSet{m}, R, [c; J.dispZ], J.yaw, qT);
        WP = [WP; qT; qD; qT]; dwell = [dwell, 0.1, J.dwell, 0.1]; %#ok<AGROW>
        rD(i) = size(WP, 1) - 1;
    end
    WP = [WP; zeros(1, 4)]; dwell = [dwell, 0]; %#ok<AGROW>
    tr = s4_make_traj(CT, WP, dwell, 0.5);
    fprintf('\n[%s] control simulation of %.1f s of motion ...\n', labels{m}, tr.t(end));
    L = s4_ctrl_simulate(CT, tr.q, tr.qd, true);
    land = zeros(3, nv); tLand = zeros(1, nv);
    for i = 1:nv
        k = find(tr.seg == -(rD(i) - 1), 1, 'last');           % end of the dispense dwell
        tLand(i) = tr.t(k);
        tip = A.fk(L.q(k,:), zeros(1, 4));                    % backlash is in L.q already
        land(:,i) = tip(1:3,4) - [C9(:, order(i)); J.dispZ];
    end
    dec = 1:10:numel(tr.t); tipE = zeros(1, numel(dec)); tipP = zeros(3, numel(dec));
    for a = 1:numel(dec)
        ga = A.fk(L.q(dec(a),:), zeros(1, 4)); gm = s4_model_fk(mdlSet{m}, tr.q(dec(a),:));
        tipP(:,a) = ga(1:3,4); tipE(a) = norm(ga(1:3,4) - gm(1:3,4))*1e3;
    end
    runs{m} = struct('WP', WP, 'tr', tr, 'L', L, 'land', land, 'tLand', tLand, ...
        'tDec', tr.t(dec), 'tipErr', tipE, 'tipPath', tipP);
end

%% ---------------- figure ----------------
fig = figure('Name', 'SCARA4 - dispensing with nominal vs calibrated model', 'Color', 'w', ...
    'Position', [40 40 1520 860]);
ax3 = axes('Parent', fig, 'Position', [0.02 0.06 0.54 0.88]);
hs = s4_draw_scene(ax3, S, true);
geo = s4_geometry(S);
hR = s4_draw_robot(ax3, geo);
s4_setup_axes3d(ax3); view(ax3, 150, 30);
hTitle = title(ax3, '', 'FontSize', 12);
plot3(ax3, runs{1}.tipPath(1,:), runs{1}.tipPath(2,:), runs{1}.tipPath(3,:), ':', 'Color', col{1}, 'LineWidth', 1);
hTrace = line(ax3, NaN, NaN, NaN, 'Color', col{2}, 'LineWidth', 1.5);
axL = axes('Parent', fig, 'Position', [0.62 0.56 0.17 0.38]); hold(axL, 'on'); grid(axL, 'on'); axis(axL, 'equal');
th = linspace(0, 2*pi, 100);
plot(axL, J.tolerance*1e3*cos(th), J.tolerance*1e3*sin(th), 'k--');
xlabel(axL, 'x error [mm]'); ylabel(axL, 'y error [mm]'); title(axL, 'Nozzle landing error (top view)');
axB = axes('Parent', fig, 'Position', [0.83 0.56 0.15 0.38]); hold(axB, 'on'); grid(axB, 'on');
xlabel(axB, 'vial'); ylabel(axB, '|3-D error| [mm]'); title(axB, 'Per vial');
axT = axes('Parent', fig, 'Position', [0.62 0.08 0.36 0.36]); hold(axT, 'on'); grid(axT, 'on');
for m = 1:2
    plot(axT, runs{m}.tDec, runs{m}.tipErr, 'Color', col{m}, 'LineWidth', 1.1, 'DisplayName', labels{m});
end
yline(axT, J.tolerance*1e3, 'k--', 'tolerance');
xlabel(axT, 't [s]'); ylabel(axT, 'tool-tip error [mm]'); legend(axT, 'Location', 'northeast');
title(axT, 'Tool-tip error along the job (real robot vs. where the model says it is)');
hNow = xline(axT, 0, 'b-');
vw = [];
if V.record
    if exist('scara4_paths', 'file') == 2
        resDir = scara4_paths().resultsDir;
    else
        resDir = fullfile(fileparts(root), 'data', 'results');
    end
    if ~isfolder(resDir), mkdir(resDir); end
    vw = VideoWriter(fullfile(resDir, 'dispense_demo.mp4'), 'MPEG-4'); vw.FrameRate = 30; open(vw);
end

%% ---------------- animation of the calibrated run ----------------
rr = runs{2}; tr = rr.tr; L = rr.L; step = max(1, round(0.04/tr.Tc));
nextVial = 1;
for k = 1:step:numel(tr.t)
    s4_set_pose(hR, A.XI, L.q(k,:) + A.offset);
    tip = A.fk(L.q(k,:), zeros(1, 4));
    set(hTrace, 'XData', [get(hTrace, 'XData'), tip(1,4)], 'YData', [get(hTrace, 'YData'), tip(2,4)], ...
        'ZData', [get(hTrace, 'ZData'), tip(3,4)]);
    set(hNow, 'Value', tr.t(k));
    while nextVial <= nv && tr.t(k) >= rr.tLand(nextVial)
        showVial(nextVial); nextVial = nextVial + 1;
    end
    set(hTitle, 'String', sprintf('Dispensing with the calibrated model  -  t = %.1f s,  vial %d of %d', ...
        tr.t(k), min(nextVial, nv), nv));
    if isempty(vw), drawnow limitrate; else, drawnow; writeVideo(vw, getframe(fig)); end
end
while nextVial <= nv, showVial(nextVial); nextVial = nextVial + 1; end
legend(axL, [plot(axL, NaN, NaN, 'x', 'Color', col{1}), plot(axL, NaN, NaN, 'o', 'Color', col{2})], ...
    labels, 'Location', 'southoutside');
e1 = sqrt(sum(runs{1}.land.^2, 1))*1e3; e2 = sqrt(sum(runs{2}.land.^2, 1))*1e3;
set(hTitle, 'String', sprintf(['Job done - mean landing error: nominal %.3f mm, calibrated %.3f mm ' ...
    '(%d/%d vials within %.1f mm)'], mean(e1), mean(e2), nnz(e2 <= J.tolerance*1e3), nv, J.tolerance*1e3));
drawnow;
if ~isempty(vw), close(vw); end
fprintf('\n===== Landing error per vial [mm] =====\nvial      '); fprintf('%7d', order);
fprintf('\nnominal   '); fprintf('%7.3f', e1); fprintf('\ncalibrated'); fprintf('%7.3f', e2); fprintf('\n');
job = struct('order', order, 'centers', C9, 'run', {runs}, 'errNominal', e1, 'errCalibrated', e2, 'fig', fig);

    function showVial(iv)
        for mm = 1:2
            ev = runs{mm}.land(:, iv)*1e3;
            if mm == 1, mk = 'x'; else, mk = 'o'; end
            plot(axL, ev(1), ev(2), mk, 'Color', col{mm}, 'MarkerSize', 8, 'LineWidth', 1.5);
            text(axL, ev(1), ev(2), sprintf(' %d', order(iv)), 'FontSize', 7, 'Color', col{mm});
            bar(axB, order(iv) + (mm - 1.5)*0.35, norm(ev), 0.35, 'FaceColor', col{mm}, 'EdgeColor', 'none');
        end
        set(hs.vials(order(iv)), 'FaceColor', [0.15 0.45 0.95], 'FaceAlpha', 0.8);
        pl = [C9(:, order(iv)); J.dispZ] + runs{2}.land(:, iv);
        plot3(ax3, pl(1), pl(2), pl(3), 'o', 'Color', col{2}, 'MarkerFaceColor', col{2}, 'MarkerSize', 5);
    end
end
