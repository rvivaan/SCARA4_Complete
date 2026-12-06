function ok = s4_test_single_point()
%S4_TEST_SINGLE_POINT  Simulation test for single-point calibration (s4_calibrate_single_point).
fprintf('Running SCARA4 single-point calibration test ...\n');
rng(11);
S = s4_params();
A = s4_actual_robot(S);
P0 = [0; 0; 0];                          % single tip point in tool frame

Qtr = s4_sample_poses(S.R, S.C.nTrain);
Qte = s4_sample_poses(S.R, 50);

Ptr = meas_tip(A, Qtr, P0, S.C.measNoise);
Pte = meas_tip(A, Qte, P0, S.C.measNoise);

% Write temporary single-point CSV to exercise s4_load_single_point_csv too
tmpCsv = [tempname '.csv'];
cleanupObj = onCleanup(@() delete_if_exists(tmpCsv)); %#ok<NASGU>
write_sp_csv(tmpCsv, Qtr, Ptr, 'train');
append_sp_csv(tmpCsv, Qte, Pte, 'test');

[models, info, err] = s4_calibrate_single_point(tmpCsv, P0, S);

mNom = mean(err(:,1));
mPoe = mean(err(:,2));
mGmm = mean(err(:,3));
fprintf('  Nominal   mean %.3f mm (max %.3f mm)\n', mNom, max(err(:,1)));
fprintf('  POE-P     mean %.3f mm (max %.3f mm)\n', mPoe, max(err(:,2)));
fprintf('  POE-P-GMM mean %.3f mm (max %.3f mm)\n', mGmm, max(err(:,3)));

% Check 6D export wrapper matches 3D single-point predictor
qchk = Qte(1,:);
p3 = s4_predict_single_point(models{3}, qchk, P0);
p6 = s4_points(s4_model_fk(info.exportModel, qchk), P0);
expDiff = norm(p3 - p6);

ok = true;
ok = check('POE-P improves over Nominal [ratio]', mPoe / mNom, 0.35) && ok;
ok = check('POE-P-GMM improves over POE-P [ratio]', mGmm / mPoe, 0.95) && ok;
ok = check('POE-P-GMM mean error < 0.25 mm', mGmm, 0.25) && ok;
ok = check('exportModel matches 3D predictor [m]', expDiff, 1e-12) && ok;
if ok, fprintf('SINGLE-POINT CALIBRATION TEST PASSED\n\n');
else,  warning('SINGLE-POINT CALIBRATION TEST FAILED'); end
end

function P = meas_tip(A, Q, P0, sig)
m = size(Q, 1); P = zeros(3, m);
for j = 1:m
    g = A.fk(Q(j,:), ones(1,4));
    P(:,j) = s4_points(g, P0) + sig*randn(3,1);
end
end

function write_sp_csv(fn, Q, P, tag)
fid = fopen(fn, 'w');
fprintf(fid, 'q1_deg,z_mm,q2_deg,q3_deg,x_mm,y_mm,z_mm,point_id,set\n');
fclose(fid);
append_sp_csv(fn, Q, P, tag);
end

function append_sp_csv(fn, Q, P, tag)
fid = fopen(fn, 'a');
r2d = 180/pi;
for j = 1:size(Q, 1)
    fprintf(fid, '%.6f,%.4f,%.6f,%.6f,%.4f,%.4f,%.4f,%s_%03d,%s\n', ...
        Q(j,1)*r2d, Q(j,2)*1e3, Q(j,3)*r2d, Q(j,4)*r2d, ...
        P(1,j)*1e3, P(2,j)*1e3, P(3,j)*1e3, tag, j, tag);
end
fclose(fid);
end

function delete_if_exists(fn)
if isfile(fn), delete(fn); end
end

function ok = check(name, val, tol)
ok = val < tol;
st = 'PASS'; if ~ok, st = 'FAIL'; end
fprintf('  [%s] %-45s %.3e (tol %.2e)\n', st, name, val, tol);
end
