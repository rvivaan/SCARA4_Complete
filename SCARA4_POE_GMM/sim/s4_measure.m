function [Pm, qTrue, dir] = s4_measure(A, Q, S)
%S4_MEASURE  Simulated measurement of the markers P0 (and the true joint angles).
%   Pm : 3 x s x m positions with Gaussian noise S.C.measNoise.
m = size(Q, 1); s = size(S.R.P0, 2);
Pm = zeros(3, s, m); qTrue = zeros(m, 4); dir = ones(m, 4);
for j = 1:m
    if strcmp(S.C.approach, 'random'), dir(j,:) = sign(randn(1, 4)); end
    [g, qTrue(j,:)] = A.fk(Q(j,:), dir(j,:));
    Pm(:,:,j) = s4_points(g, S.R.P0) + S.C.measNoise*randn(3, s);
end
end
