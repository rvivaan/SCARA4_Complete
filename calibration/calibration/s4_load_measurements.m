function [Q, Pm, Pt] = s4_load_measurements(csvFile, S)
%S4_LOAD_MEASUREMENTS  Read a measurement CSV (format: see s4_calibrate_from_csv).
D = readmatrix(csvFile);
D = D(all(isfinite(D(:,1:13)), 2), :);
d = pi/180;
Q = [D(:,1)*d, D(:,2)*1e-3, D(:,3)*d, D(:,4)*d];
m = size(D, 1); s = size(S.R.P0, 2);
Pm = zeros(3, s, m);
for j = 1:m, Pm(:,:,j) = reshape(D(j, 5:4+3*s), 3, s)*1e-3; end
Pt = [];
if size(D, 2) >= 4 + 3*s + 3, Pt = D(:, 5+3*s:7+3*s)'*1e-3; end
end
