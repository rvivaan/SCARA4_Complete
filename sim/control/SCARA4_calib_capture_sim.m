function res = SCARA4_calib_capture_sim(nVisit, saveOutputs)
%SCARA4_CALIB_CAPTURE_SIM  Firmware-equivalent closed-loop capture simulation on the plate.
%   Simulates visiting nVisit calibration dots from cad/calibration_fixtures/points.csv
%   using the 2 mm same-direction approach sequence:
%     safe travel height -> XY + pre-offset -> contact pose (z_joint_contact_mm) -> dwell.
%   Saves SCARA4_calib_capture_sim.png and .mat into data/results/.

if nargin < 1 || isempty(nVisit), nVisit = 20; end
if nargin < 2, saveOutputs = true; end

here = fileparts(mfilename('fullpath'));
repoRoot = fileparts(fileparts(here));
if exist('scara4_paths', 'file') ~= 2 && isfile(fullfile(repoRoot, 'setup_paths.m'))
    addpath(repoRoot); setup_paths();
end
paths = scara4_paths();
[pts, tipParams] = s4_read_plate_points(paths.calibPointsCsv, paths.calibTipParamsCsv);

% Pick train dots and order by nearest-neighbour XY path for minimal slew time
isTrain = arrayfun(@(p) strcmpi(p.set, 'train'), pts);
trainPts = pts(isTrain);
nVisit = min(nVisit, numel(trainPts));
order = greedy_nn_order(trainPts, nVisit);
selPts = trainPts(order);

S = s4_params();
S.R.tipZ = tipParams.tip_z_home_mm * 1e-3;
nom = s4_nominal_model(S.R);
CT = S.CT;
CT.DT_SIM = 25e-6;                       % exact 40 kHz step-generator ISR

d = pi/180;
zContact = tipParams.z_joint_contact_mm * 1e-3;
zTravel  = zContact + 0.015;             % 15 mm lift between dots
offPre   = [-0.5*d, +0.002, -0.5*d, 0];  % same-direction 2 mm Z + 0.5 deg J1/J2 pre-offset

% Build waypoint list: home -> (lift -> pre-approach -> contact) per dot -> home
WP = zeros(1 + 3*nVisit + 1, 4);
dwell = 0.05 * ones(1, size(WP, 1) - 1);
captureWpIdx = zeros(nVisit, 1);
row = 1;
for k = 1:nVisit
    qn = selPts(k).q_nom_deg_mm;
    qTgt = [qn(1)*d, zContact, qn(3)*d, qn(4)*d];
    qPrev = WP(row, :);
    WP(row+1, :) = [qPrev(1), zTravel, qPrev(3), qPrev(4)];
    WP(row+2, :) = qTgt + offPre;
    WP(row+3, :) = qTgt;
    dwell(row+2) = 0.25;                 % 250 ms settle dwell at contact before POSE read
    captureWpIdx(k) = row + 3;
    row = row + 3;
end
WP(end, :) = [0, 0, 0, 0];

tr = s4_make_traj(CT, WP, dwell, 0.3);
L = s4_ctrl_simulate(CT, tr.q, tr.qd, true, false);

% Evaluate joint and tip errors at the end of each contact dwell
capErrXY_mm = zeros(nVisit, 1);
capErrZ_mm  = zeros(nVisit, 1);
capIdx = zeros(nVisit, 1);
for k = 1:nVisit
    segId = -(captureWpIdx(k) - 1);
    idx = find(tr.seg == segId, 1, 'last');
    capIdx(k) = idx;
    gRef  = s4_fk(nom.XI, nom.M, tr.q(idx,:));
    gTrue = s4_fk(nom.XI, nom.M, L.q(idx,:));
    capErrXY_mm(k) = norm(gTrue(1:2,4) - gRef(1:2,4)) * 1e3;
    capErrZ_mm(k)  = (gTrue(3,4) - gRef(3,4)) * 1e3;
end

tPerDot = L.t(end) / nVisit;
est200_min = (tPerDot * 200) / 60;

fprintf('=== Calibration Capture Control Simulation (%d train dots, 2 mm approach) ===\n', nVisit);
fprintf('  Simulated duration : %.1f s (%.2f s/dot -> est. %.1f min for 200 dots)\n', ...
    L.t(end), tPerDot, est200_min);
fprintf('  Max lead [FS]      : [%.2f %.2f %.2f %.2f]\n', max(abs(L.lead)));
fprintf('  Total slips        : [%d %d %d %d]\n', L.slips);
fprintf('  Peak STEP rate [kHz]: [%.1f %.1f %.1f %.1f]\n', max(abs(L.f))/1e3);
fprintf('  Capture XY err [mm]: mean %.4f | max %.4f\n', mean(capErrXY_mm), max(capErrXY_mm));
fprintf('  Capture Z  err [mm]: mean %.4f | max %.4f\n', mean(abs(capErrZ_mm)), max(abs(capErrZ_mm)));

if saveOutputs
    if ~isfolder(paths.resultsDir), mkdir(paths.resultsDir); end
    fig = figure('Name', 'SCARA4 Calibration Capture Control Sim', 'Color', 'w', 'Position', [70 70 1150 750]);
    try, theme(fig, 'light'); catch, end

    subplot(2,2,1);
    stem(1:nVisit, capErrXY_mm, 'filled', 'LineWidth', 1.2); grid on;
    xlabel('Captured dot #'); ylabel('XY error [mm]');
    title('Tool-tip XY error at capture instant');

    subplot(2,2,2);
    stem(1:nVisit, capErrZ_mm, 'filled', 'LineWidth', 1.2); grid on;
    xlabel('Captured dot #'); ylabel('Z error [mm]');
    title('Tool-tip Z error at capture instant');

    subplot(2,2,3);
    plot(L.t, L.lead); grid on;
    yline(CT.LEAD_MAX_FS, 'r--'); yline(-CT.LEAD_MAX_FS, 'r--');
    xlabel('t [s]'); ylabel('full steps');
    legend({'J1','Z','J2','J3'}, 'Location', 'best');
    title('Motor field lead over rotor');

    subplot(2,2,4);
    plot(L.t, L.f / 1e3); grid on;
    yline(CT.F_STEP_MAX/1e3, 'r--'); yline(-CT.F_STEP_MAX/1e3, 'r--');
    xlabel('t [s]'); ylabel('kHz');
    legend({'J1','Z','J2','J3'}, 'Location', 'best');
    title('STEP rate (limit = 25 kHz)');

    exportgraphics(fig, fullfile(paths.resultsDir, 'SCARA4_calib_capture_sim.png'), 'Resolution', 150);
end

res = struct('nVisit', nVisit, 'duration_s', L.t(end), 'est200_min', est200_min, ...
    'slips', L.slips, 'maxLeadFS', max(abs(L.lead)), 'peakStep_kHz', max(abs(L.f))/1e3, ...
    'capErrXY_mm', capErrXY_mm, 'capErrZ_mm', capErrZ_mm, 'L', L, 'tr', tr);

if saveOutputs
    save(fullfile(paths.resultsDir, 'SCARA4_calib_capture_sim.mat'), 'res');
    fprintf('Saved SCARA4_calib_capture_sim.png and .mat in %s\n', paths.resultsDir);
end
end

function order = greedy_nn_order(pts, nPick)
xy = [[pts.x]' [pts.y]'];
used = false(numel(pts), 1);
order = zeros(nPick, 1);
[~, cur] = min(hypot(xy(:,1), xy(:,2)));
for k = 1:nPick
    order(k) = cur;
    used(cur) = true;
    if k == nPick, break; end
    d2 = sum((xy - xy(cur,:)).^2, 2);
    d2(used) = inf;
    [~, cur] = min(d2);
end
end
