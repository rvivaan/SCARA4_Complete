function err = s4_evaluate(models, Q, A, P0t, sig, dirMode)
%S4_EVALUATE  Position error of the independent test point P0t (paper Table I):
%   |measured - predicted| for every model and pose [mm].
if nargin < 6, dirMode = 'same'; end
m = size(Q, 1); err = zeros(m, numel(models));
for j = 1:m
    dir = ones(1, 4);
    if strcmp(dirMode, 'random'), dir = sign(randn(1, 4)); end
    pt = s4_points(A.fk(Q(j,:), dir), P0t) + sig*randn(3, 1);
    for k = 1:numel(models)
        err(j,k) = norm(pt - s4_points(s4_model_fk(models{k}, Q(j,:)), P0t))*1e3;
    end
end
end
