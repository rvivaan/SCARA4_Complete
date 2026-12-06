function out = s4_sim_calib_plate(saveOutputs)
%S4_SIM_CALIB_PLATE  End-to-end calibration simulation on the generated plate (cad/calibration_fixtures).
%   1. Cross-checks all 200 rows of cad/calibration_fixtures/points.csv against MATLAB s4_fk.
%   2. Simulates single-point V-bit pointer calibration on the 150 train + 50 test dots
%      for both 'same'-direction approach and 'random'-direction approach (backlash).
%   3. Evaluates Z-extrapolation at Z_joint = 0 mm (vial-rack height) for flat-plate-only
%      calibration vs 2-height calibration (adding a +40 mm spacer plane).
%   4. Saves calib_plate_sim_results.png and .mat into data/results/ when saveOutputs is true.

if nargin < 1, saveOutputs = true; end

here = fileparts(mfilename('fullpath'));
repoRoot = fileparts(fileparts(here));
if exist('scara4_paths', 'file') ~= 2 && isfile(fullfile(repoRoot, 'setup_paths.m'))
    addpath(repoRoot); setup_paths();
end
paths = scara4_paths();

[pts, tipParams] = s4_read_plate_points(paths.calibPointsCsv, paths.calibTipParamsCsv);
S = s4_params();
% Override ASSUMED R.tipZ (0.120 m) with exact CAD pointer height from tip_params.csv
S.R.tipZ = tipParams.tip_z_home_mm * 1e-3;
nom = s4_nominal_model(S.R);

d = pi/180;
nAll = numel(pts);
Q_all = zeros(nAll, 4);
P_csv = zeros(3, nAll);
isTrain = false(nAll, 1);
isTest  = false(nAll, 1);
for k = 1:nAll
    q = pts(k).q_nom_deg_mm;
    Q_all(k,:) = [q(1)*d, q(2)*1e-3, q(3)*d, q(4)*d];
    P_csv(:,k) = [pts(k).x; pts(k).y; pts(k).z] * 1e-3;
    isTrain(k) = strcmpi(pts(k).set, 'train');
    isTest(k)  = strcmpi(pts(k).set, 'test');
end

%% 1) Python vs MATLAB nominal FK cross-check
P_fk = zeros(3, nAll);
for k = 1:nAll
    g = s4_fk(nom.XI, nom.M, Q_all(k,:));
    P_fk(:,k) = g(1:3, 4);
end
fkErrXY_mm = max(hypot(P_fk(1,:) - P_csv(1,:), P_fk(2,:) - P_csv(2,:))) * 1e3;
fkErrZ_mm  = max(abs(P_fk(3,:) - P_csv(3,:))) * 1e3;
fprintf('=== 1) Python calib_cad vs MATLAB s4_fk (%d points, tipZ = %.3f mm, z_contact = %.3f mm) ===\n', ...
    nAll, tipParams.tip_z_home_mm, tipParams.z_joint_contact_mm);
fprintf('  Max XY diff: %.4e mm | Max Z diff: %.4e mm\n', fkErrXY_mm, fkErrZ_mm);
% config.yaml rounds q1_home/q2_home/L1/L2 to 3 decimals vs 6-digit pJ2/pJ3 (~2.1 um diff)
if fkErrXY_mm >= 1e-2 || fkErrZ_mm >= 1e-3
    error('s4_sim_calib_plate:fkMismatch', ...
        'Python/MATLAB FK mismatch (XY=%.4g mm, Z=%.4g mm).', fkErrXY_mm, fkErrZ_mm);
end

%% 2) Simulated flat-plate single-point calibration (same vs random approach)
rng(S.C.seed);
A = s4_actual_robot(S);
P0 = [0; 0; 0];                          % coaxial V-bit tip
Qtr = Q_all(isTrain, :);  Qte = Q_all(isTest, :);

Ptr_same = meas_tip(A, Qtr, P0, S.C.measNoise, 'same');
Pte_same = meas_tip(A, Qte, P0, S.C.measNoise, 'same');
[mdlSame, infoSame, errSame] = s4_calibrate_single_point(Qtr, Ptr_same, Qte, Pte_same, P0, S);

Ptr_rand = meas_tip(A, Qtr, P0, S.C.measNoise, 'random');
Pte_rand = meas_tip(A, Qte, P0, S.C.measNoise, 'random');
[mdlRand, ~, errRand] = s4_calibrate_single_point(Qtr, Ptr_rand, Qte, Pte_rand, P0, S);

fprintf('\n=== 2) Flat-plate calibration (150 train, 50 test @ Z = %.3f mm) ===\n', tipParams.z_joint_contact_mm);
fprintf('%-12s %-10s %10s %10s %10s\n', 'Approach', 'Model', 'Mean[mm]', 'P95[mm]', 'Max[mm]');
lbl = {'Nominal', 'POE-P', 'POE-P-GMM'};
for k = 1:3
    fprintf('%-12s %-10s %10.3f %10.3f %10.3f\n', 'same', lbl{k}, ...
        mean(errSame(:,k)), prctile_simple(errSame(:,k), 95), max(errSame(:,k)));
end
for k = 1:3
    fprintf('%-12s %-10s %10.3f %10.3f %10.3f\n', 'random', lbl{k}, ...
        mean(errRand(:,k)), prctile_simple(errRand(:,k), 95), max(errRand(:,k)));
end

%% 3) Z-height extrapolation check (Z = -70.967 mm plate -> Z = 0 mm elevated height)
idx30 = round(linspace(1, size(Qtr,1), 30));
Q_spacer = Qtr(idx30, :);
Q_spacer(:,2) = Q_spacer(:,2) + 0.040;   % +40 mm spacer block above plate
P_spacer = meas_tip(A, Q_spacer, P0, S.C.measNoise, 'same');
Q_2h = [Qtr; Q_spacer];
P_2h = [Ptr_same, P_spacer];

% Evaluate on 50 independent poses at Z_joint = 0 mm (vial-rack height)
Q_elev = Qte;
Q_elev(:,2) = 0.0;
P_elev = meas_tip(A, Q_elev, P0, S.C.measNoise, 'same');
[~, ~, err2hPlate] = s4_calibrate_single_point(Q_2h, P_2h, Qte, Pte_same, P0, S);
[mdl2h, ~, err2hElev] = s4_calibrate_single_point(Q_2h, P_2h, Q_elev, P_elev, P0, S);

errFlatElev = zeros(size(Q_elev, 1), 3);
for j = 1:size(Q_elev, 1)
    for k = 1:3
        errFlatElev(j,k) = norm(P_elev(:,j) - s4_predict_single_point(mdlSame{k}, Q_elev(j,:), P0)) * 1e3;
    end
end

fprintf('\n=== 3) Z-height extrapolation check (evaluated at Z_joint = 0 mm, +71 mm above plate) ===\n');
fprintf('%-16s %-10s %10s %10s\n', 'Calibration', 'Model', 'Mean[mm]', 'Max[mm]');
for k = 1:3
    fprintf('%-16s %-10s %10.3f %10.3f\n', 'Flat plate only', lbl{k}, mean(errFlatElev(:,k)), max(errFlatElev(:,k)));
end
for k = 1:3
    fprintf('%-16s %-10s %10.3f %10.3f\n', 'Plate + 40mm sp', lbl{k}, mean(err2hElev(:,k)), max(err2hElev(:,k)));
end

%% 4) Summary figure and MAT file
if saveOutputs
    if ~isfolder(paths.resultsDir), mkdir(paths.resultsDir); end
    fig = figure('Name', 'SCARA4 Calibration Plate Simulation', 'Color', 'w', 'Position', [60 60 1200 800]);
    try, theme(fig, 'light'); catch, end

    subplot(2,2,1); hold on; grid on; axis equal;
    xy = P_csv(1:2, isTest) * 1e3;
    vNom = zeros(2, size(xy,2)); vCal = zeros(2, size(xy,2));
    for j = 1:size(xy,2)
        pN = s4_predict_single_point(mdlSame{1}, Qte(j,:), P0);
        pC = s4_predict_single_point(mdlSame{3}, Qte(j,:), P0);
        vNom(:,j) = (Pte_same(1:2,j) - pN(1:2)) * 1e3;
        vCal(:,j) = (Pte_same(1:2,j) - pC(1:2)) * 1e3;
    end
    sc = 25;
    quiver(xy(1,:), xy(2,:), sc*vNom(1,:), sc*vNom(2,:), 0, 'Color', [0.85 0.25 0.15], 'LineWidth', 1.1);
    quiver(xy(1,:), xy(2,:), sc*vCal(1,:), sc*vCal(2,:), 0, 'Color', [0.10 0.50 0.20], 'LineWidth', 1.3);
    legend('Nominal (x25)', 'POE-P-GMM (x25)', 'Location', 'best');
    title('50 Test Dots on Plate (XY Error Vectors)'); xlabel('X [mm]'); ylabel('Y [mm]');

    subplot(2,2,2);
    bar([mean(errSame,1); mean(errRand,1)]); grid on;
    set(gca, 'XTickLabel', {'Same approach', 'Random approach'});
    legend(lbl, 'Location', 'northwest');
    ylabel('Mean 3D error [mm]'); title('Plate Test Error: Approach Direction Effect');

    subplot(2,2,3);
    bar([mean(errFlatElev,1); mean(err2hElev,1)]); grid on;
    set(gca, 'XTickLabel', {'Flat plate only', 'Plate + 40mm spacer'});
    legend(lbl, 'Location', 'northeast');
    ylabel('Mean 3D error [mm]'); title('Extrapolation to Vial-Rack Height (Z = 0 mm)');

    subplot(2,2,4); hold on; grid on;
    cols = {[0.85 0.25 0.15], [0.10 0.40 0.80], [0.10 0.55 0.25]};
    for k = 1:3
        es = sort(errSame(:,k));
        plot(es, (1:numel(es))/numel(es)*100, 'Color', cols{k}, 'LineWidth', 1.5);
    end
    legend(lbl, 'Location', 'southeast');
    xlabel('3D error [mm]'); ylabel('Percentile [%]'); title('Plate Test Error CDF (Same Approach)');

    exportgraphics(fig, fullfile(paths.resultsDir, 'calib_plate_sim_results.png'), 'Resolution', 150);
end

out = struct( ...
    'fkErrXY_mm', fkErrXY_mm, 'fkErrZ_mm', fkErrZ_mm, ...
    'errSame', errSame, 'errRand', errRand, ...
    'errFlatElev', errFlatElev, 'err2hElev', err2hElev, ...
    'err2hPlate', err2hPlate, 'mdlSame', {mdlSame}, 'mdl2h', {mdl2h}, ...
    'infoSame', infoSame, 'tipParams', tipParams);

if saveOutputs
    save(fullfile(paths.resultsDir, 'calib_plate_sim_results.mat'), 'out');
    fprintf('\nSaved calib_plate_sim_results.png and .mat in %s\n', paths.resultsDir);
end
end

function P = meas_tip(A, Q, P0, sig, dirMode)
m = size(Q, 1); P = zeros(3, m);
for j = 1:m
    if strcmp(dirMode, 'random'), dir = sign(randn(1,4)); dir(dir == 0) = 1;
    else,                         dir = ones(1,4); end
    g = A.fk(Q(j,:), dir);
    P(:,j) = s4_points(g, P0) + sig*randn(3,1);
end
end

function v = prctile_simple(x, p)
xs = sort(x(:));
idx = max(1, min(numel(xs), ceil(p/100 * numel(xs))));
v = xs(idx);
end
