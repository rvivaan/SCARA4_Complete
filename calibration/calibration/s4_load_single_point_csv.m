function D = s4_load_single_point_csv(csvFile)
%S4_LOAD_SINGLE_POINT_CSV  Load single-point calibration CSV.
%   Expected columns:
%     q1_deg, z_mm, q2_deg, q3_deg, x_mm, y_mm, z_mm, point_id, set
%   Parses by column index because z_mm appears twice (joint Z and point Z).
%   Returns struct D with Q (m x 4, rad/m), P (3 x m, m), point_id, set,
%   trainIdx, and testIdx.

raw = readcell(csvFile);
if isempty(raw)
    error('s4:emptyCsv', 'No rows found in %s.', csvFile);
end

% Drop optional header row if first cell is not numeric
if ~isnumeric(raw{1,1}) || ~isfinite(raw{1,1})
    raw = raw(2:end, :);
end
if isempty(raw)
    error('s4:emptyCsv', 'No data rows found in %s.', csvFile);
end
if size(raw, 2) < 9
    error('s4:badCsv', 'Expected 9 columns in %s, found %d.', csvFile, size(raw, 2));
end

num = nan(size(raw, 1), 7);
for r = 1:size(raw, 1)
    for c = 1:7
        v = raw{r, c};
        if isnumeric(v) && isscalar(v)
            num(r, c) = double(v);
        elseif ischar(v) || isstring(v)
            num(r, c) = str2double(v);
        end
    end
end
valid = all(isfinite(num), 2);
num = num(valid, :);
raw = raw(valid, :);

d = pi/180;
D = struct();
D.Q = [num(:,1)*d, num(:,2)*1e-3, num(:,3)*d, num(:,4)*d];
D.P = num(:,5:7)' * 1e-3;
D.point_id = string(raw(:,8));
D.set = lower(strtrim(string(raw(:,9))));
D.trainIdx = (D.set == "train");
D.testIdx  = (D.set == "test");
end
