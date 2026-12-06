function [models, info, err] = s4_calibrate_from_csv(trainCsv, testCsv)
%S4_CALIBRATE_FROM_CSV  Run the paper's algorithm on REAL measurements.
%   CSV columns (one row per pose, header line allowed):
%     q1_deg, z_mm, q2_deg, q3_deg, P1x, P1y, P1z, P2x, P2y, P2z, P3x, P3y, P3z [, Ptx, Pty, Ptz]
%   Joint values: from the motor encoders, relative to home (same as the firmware).
%   P1..P3 = the markers of s4_params R.P0 (in mm, base frame). Pt = test point (optional).
%   Write an empty template with s4_write_measurement_template.
S = s4_params();
[Q, Pm, Pt] = s4_load_measurements(trainCsv, S);
[models, info] = s4_calibrate(Q, Pm, S);
err = [];
if nargin > 1 && ~isempty(testCsv)
    [Qt, ~, Ptt] = s4_load_measurements(testCsv, S);
    if isempty(Ptt), error('The test CSV needs the test-point columns Ptx, Pty, Ptz.'); end
    err = zeros(size(Qt,1), numel(models));
    for j = 1:size(Qt,1)
        for k = 1:numel(models)
            err(j,k) = norm(Ptt(:,j) - s4_points(s4_model_fk(models{k}, Qt(j,:)), S.R.P0test))*1e3;
        end
    end
    names = cellfun(@(m) m.name, models, 'UniformOutput', false);
    fprintf('\nMean test-point error [mm]\n'); disp(array2table(mean(err,1), 'VariableNames', strrep(names,'-','_')));
end
if ~isempty(Pt), info.trainTestPoint = Pt; end
end
