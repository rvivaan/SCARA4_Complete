function res = s4_demo_calibration(S, A)
%S4_DEMO_CALIBRATION  Visual simulation of the paper's three-stage calibration on SCARA4.
%   Stage 1  the robot visits random poses; the measurement system measures the
%            three markers P0 on the tool (green cloud = everything measured)
%   Stage 2  POE parameters identified from POSITION data only (POE-P) and, for
%            comparison, from full pose (POE). Identified joint axes are drawn
%            with their errors magnified.
%   Stage 3  SVD pose estimates -> residual twists eps -> GMM trained with EM; the
%            number of components is chosen by cross-validation
%   Stage 4  independent test poses: arrows show each model's prediction error of
%            the test point (magnified), and the error curves build up live
%   Returns res with the models, errors per data set and everything needed to plot.

R = S.R; C = S.C; V = S.V; d = pi/180;
root = fileparts(fileparts(mfilename('fullpath')));
names = {'Nominal', 'POE', 'POE-P', 'POE-GMM', 'POE-P-GMM'};
mCol  = {[0.85 0.20 0.15], [0.60 0.40 0.80], [0.10 0.45 0.85], [0.95 0.60 0.10], [0.10 0.65 0.25]};

%% ---------------- figure ----------------
fig = figure('Name', 'SCARA4 - POE-P-GMM calibration (visual simulation)', 'Color', 'w', ...
    'Position', [30 40 1520 860]);
ax3 = axes('Parent', fig, 'Position', [0.02 0.06 0.54 0.88]);
hs = s4_draw_scene(ax3, S, false);
geo = s4_geometry(S);
hR = s4_draw_robot(ax3, geo);
s4_set_pose(hR, A.XI, A.offset);
s4_setup_axes3d(ax3);
hTitle = title(ax3, '', 'FontSize', 12);
axIt = axes('Parent', fig, 'Position', [0.62 0.71 0.35 0.23]);
axG  = axes('Parent', fig, 'Position', [0.62 0.39 0.33 0.24]);
axE  = axes('Parent', fig, 'Position', [0.62 0.07 0.35 0.24]);
vw = [];
if V.record
    if exist('scara4_paths', 'file') == 2
        resDir = scara4_paths().resultsDir;
    else
        resDir = fullfile(fileparts(root), 'data', 'results');
    end
    if ~isfolder(resDir), mkdir(resDir); end
    vw = VideoWriter(fullfile(resDir, 'calibration_demo.mp4'), 'MPEG-4');
    vw.FrameRate = 30; open(vw);
end

%% ---------------- Stage 1: data collection ----------------
Q = s4_sample_poses(R, C.nTrain);
[Pm, qTrue] = s4_measure(A, Q, S);
cloud = line(ax3, NaN, NaN, NaN, 'LineStyle', 'none', 'Marker', '.', 'MarkerSize', 7, ...
    'Color', [0.10 0.60 0.20]);
beams = gobjects(0);
qPrev = A.offset;
for j = 1:C.nTrain
    if V.animate && j <= V.animPoses
        setTitle('Stage 1/4 - measurement pose %d of %d', j, C.nTrain);
        s4_animate_joint_move(hR, A.XI, qPrev, qTrue(j,:), V.framesPerMove, @grab);
        delete(beams);
        P = Pm(:,:,j); tr = repmat(hs.tracker, 1, size(P, 2));
        beams = line(ax3, [tr(1,:); P(1,:)], [tr(2,:); P(2,:)], [tr(3,:); P(3,:)], ...
            'Color', [1 0.25 0.25], 'LineWidth', 0.8);
        grab();
    end
    set(cloud, 'XData', [get(cloud, 'XData'), Pm(1,:,j)], ...
               'YData', [get(cloud, 'YData'), Pm(2,:,j)], ...
               'ZData', [get(cloud, 'ZData'), Pm(3,:,j)]);
    qPrev = qTrue(j,:);
end
delete(beams);
s4_set_pose(hR, A.XI, qPrev);
setTitle('Stage 1/4 - %d poses measured (%d marker positions)', C.nTrain, C.nTrain*size(R.P0, 2));

%% ---------------- Stage 2: identification ----------------
s4_animate_joint_move(hR, A.XI, qPrev, A.offset, 2*V.framesPerMove, @grab);
setTitle('Stage 2/4 - identifying the POE parameters from POSITION data only (Eq. 29-35)');
cla(axIt); hold(axIt, 'on'); grid(axIt, 'on'); set(axIt, 'YScale', 'log');
hItP = plot(axIt, NaN, NaN, 'o-', 'Color', mCol{3}, 'LineWidth', 1.5, 'DisplayName', 'POE-P (position only) [m]');
hItF = plot(axIt, NaN, NaN, 's--', 'Color', mCol{2}, 'LineWidth', 1.2, 'DisplayName', 'POE (full pose) [mixed]');
xlabel(axIt, 'iteration'); ylabel(axIt, 'RMS residual');
title(axIt, 'Stage 2: iterative least squares, Eq. (35)'); legend(axIt, 'Location', 'northeast');
nomLines = drawAxes(s4_nominal_model(R), [0.45 0.45 0.45], '--');
idLines = gobjects(0);
txtAx = text(ax3, R.pJ3(1), R.pJ3(2), 0.46, sprintf('identified axes: errors x%d', V.magnify), ...
    'Color', mCol{3}, 'FontWeight', 'bold');
cb.iterPos  = @(it, rms, mdl) onIter(hItP, it, rms, mdl, true);
cb.iterPose = @(it, rms, mdl) onIter(hItF, it, rms, mdl, false);
cb.stage3   = @(evt) setTitle(['Stage 3/4 - SVD pose estimates (Eq. 37-41), residuals (Eq. 42), ' ...
                               'GMM via EM + cross-validation']);
[models, info] = s4_calibrate(Q, Pm, S, cb);
delete([nomLines(:); idLines(:)]); delete(txtAx);

%% ---------------- Stage 3: GMM picture ----------------
gm = models{5}.gmm;
eP = zeros(C.nTrain, 1);
for j = 1:C.nTrain
    Pp = s4_points(s4_model_fk(models{3}, Q(j,:)), R.P0);
    eP(j) = mean(sqrt(sum((Pp - Pm(:,:,j)).^2, 1)))*1e3;
end
cla(axG); hold(axG, 'on'); grid(axG, 'on');
scatter(axG, Q(:,1)/d, Q(:,3)/d, 30, eP, 'filled');
colormap(axG, parula); cbar = colorbar(axG); cbar.Label.String = 'marker error after POE-P [mm]';
ii = [7 9]; t = linspace(0, 2*pi, 80);
for k = 1:gm.K
    mu = gm.G.mu(ii,k).*gm.sdX(ii)' + gm.muX(ii)';
    Sg = gm.G.Sigma(ii,ii,k).*(gm.sdX(ii)'*gm.sdX(ii));
    [Ve, De] = eig(Sg);
    xy = mu + 2*Ve*sqrt(max(De, 0))*[cos(t); sin(t)];
    plot(axG, xy(1,:)/d, xy(2,:)/d, 'k-', 'LineWidth', 1.2);
    plot(axG, mu(1)/d, mu(2)/d, 'k+', 'MarkerSize', 10, 'LineWidth', 1.5);
end
xlabel(axG, 'J1 [deg]'); ylabel(axG, 'J2 [deg]');
if isnan(gm.cvErr(1)), cvTxt = 'K fixed'; else, cvTxt = 'chosen by cross-validation'; end
title(axG, sprintf('Stage 3: GMM with K = %d (%s), 2\\sigma ellipses', gm.K, cvTxt));
grab();

%% ---------------- Stage 4: validation ----------------
setTitle('Stage 4/4 - validation on independent test poses (arrows = test-point error x%d)', V.magnify);
QT = cell(1, numel(C.nTest)); errT = QT;
errTrain = s4_evaluate(models, Q, A, R.P0test, C.measNoise, C.approach);
for t = 1:numel(C.nTest)
    QT{t} = s4_sample_poses(R, C.nTest(t));
    errT{t} = s4_evaluate(models, QT{t}, A, R.P0test, C.measNoise, C.approach);
end
Qv = QT{end}; Ev = errT{end}; show = [1 3 5];
cla(axE); hold(axE, 'on'); grid(axE, 'on');
hE = gobjects(1, 3);
for k = 1:3
    hE(k) = plot(axE, NaN, NaN, '-', 'Color', mCol{show(k)}, 'LineWidth', 1.3, 'DisplayName', names{show(k)});
end
xlabel(axE, 'measurement configuration'); ylabel(axE, 'test-point error [mm]');
title(axE, sprintf('Stage 4: test set with %d poses (paper Fig. 2b)', size(Qv, 1)));
legend(axE, 'Location', 'northeast'); xlim(axE, [0 size(Qv, 1) + 1]);
hArr = gobjects(1, 3);
for k = 1:3
    hArr(k) = line(ax3, NaN, NaN, NaN, 'Color', mCol{show(k)}, 'LineWidth', 2.5);
end
hPt = line(ax3, NaN, NaN, NaN, 'Marker', 'o', 'MarkerSize', 7, 'MarkerFaceColor', 'k', 'Color', 'k');
qPrev = A.offset;
for j = 1:size(Qv, 1)
    if V.animate && j <= V.animPoses
        [gT, qT] = A.fk(Qv(j,:));
        s4_animate_joint_move(hR, A.XI, qPrev, qT, V.framesPerMove, @grab);
        qPrev = qT;
        pt = s4_points(gT, R.P0test);
        set(hPt, 'XData', pt(1), 'YData', pt(2), 'ZData', pt(3));
        for k = 1:3
            pp = s4_points(s4_model_fk(models{show(k)}, Qv(j,:)), R.P0test);
            pe = pt + V.magnify*(pp - pt);
            set(hArr(k), 'XData', [pt(1) pe(1)], 'YData', [pt(2) pe(2)], 'ZData', [pt(3) pe(3)]);
        end
    end
    for k = 1:3
        set(hE(k), 'XData', 1:j, 'YData', Ev(1:j, show(k))');
    end
    if V.animate && j <= V.animPoses, grab(); end
end
grab();

%% ---------------- results ----------------
tab = zeros(1 + numel(C.nTest), numel(models));
tab(1,:) = mean(errTrain, 1);
for t = 1:numel(C.nTest), tab(1+t,:) = mean(errT{t}, 1); end
fprintf('\n===== Mean test-point error [mm] (paper Table I layout) =====\n');
fprintf('%-11s', 'Method'); fprintf('   set %d', 1:size(tab,1)); fprintf('\n');
for k = 1:numel(models)
    fprintf('%-11s', names{k}); fprintf('%8.3f', tab(:,k)); fprintf('\n');
end
fprintf('(set 1 = training set, %d poses; sets 2-%d = independent test sets)\n', C.nTrain, size(tab,1));
fprintf('GMM components: POE-P-GMM K = %d, POE-GMM K = %d\n', models{5}.gmm.K, models{4}.gmm.K);
setTitle('Done: POE-P-GMM mean test error %.3f mm (nominal %.3f mm, POE-P %.3f mm)', ...
    mean(tab(2:end,5)), mean(tab(2:end,1)), mean(tab(2:end,3)));
if ~isempty(vw), close(vw); end
res = struct('models', {models}, 'names', {names}, 'colors', {mCol}, 'info', info, ...
    'Q', Q, 'Pm', Pm, 'QT', {QT}, 'errTrain', errTrain, 'errTest', {errT}, 'table', tab, 'fig', fig);

%% ======================= nested helpers =======================
    function grab()
        if isempty(vw), drawnow limitrate; else, drawnow; writeVideo(vw, getframe(fig)); end
    end
    function setTitle(fmt, varargin)
        set(hTitle, 'String', sprintf(fmt, varargin{:})); grab();
    end
    function onIter(hL, it, rms, mdl, drawIt)
        set(hL, 'XData', [get(hL, 'XData'), it], 'YData', [get(hL, 'YData'), rms]);
        if drawIt
            delete(idLines);
            idLines = drawAxes(mdl, mCol{3}, '-');
        end
        grab();
    end
    function hl = drawAxes(mdl, clr, ls)
        % joint axes at the home pose; position and tilt errors magnified
        nm = s4_nominal_model(R); hl = gobjects(1, 4); mg = V.magnify;
        for i = 1:4
            xi = mdl.XI(:,i); xn = nm.XI(:,i);
            if R.types(i) == 'P'
                u = xi(4:6)/norm(xi(4:6)); un = [0; 0; 1];
                p0 = [R.pJ1(1:2) + [-0.0326; 0.0346]; 0]; pn = p0;
            else
                u = xi(1:3)/norm(xi(1:3)); un = xn(1:3);
                p0 = cross(xi(1:3), xi(4:6))/norm(xi(1:3))^2; p0 = p0 - p0(3)/u(3)*u;
                pn = cross(xn(1:3), xn(4:6)); pn = pn - pn(3)*un;
            end
            pv = pn + mg*(p0 - pn); uv = un + mg*(u - un); uv = uv/uv(3);
            pTop = pv + 0.46*uv;
            hl(i) = line(ax3, [pv(1) pTop(1)], [pv(2) pTop(2)], [pv(3) pTop(3)], ...
                'Color', clr, 'LineStyle', ls, 'LineWidth', 2);
        end
    end
end
