function [Xi, xst, info] = calibrate_poe_fullpose(Xi, xst, Q, Theta, C)
%CALIBRATE_POE_FULLPOSE  Comparison method "POE": full-pose identification (paper Eqs. 8-16).
%   Rotation rows are multiplied by C.rot_weight_mm so that rad and mm residuals are
%   comparable (the paper notes this scale choice is "tricky").
m = size(Q,1);  n = size(Q,2);  W = [C.rot_weight_mm*ones(3,1); ones(3,1)];
info.rms = zeros(C.max_iter,1);
for it = 1:C.max_iter
    Y = zeros(6*m,1);  JJ = zeros(6*m, 6*n+6);
    for k = 1:m
        g = poe_fk(Xi, xst, Q(k,:).');
        Y(6*(k-1)+(1:6))    = W.*log_se3(Theta{k}/g);
        JJ(6*(k-1)+(1:6),:) = W.*poe_jacobian(Xi, xst, Q(k,:).');
    end
    info.rms(it) = sqrt(mean(Y.^2));
    x = pinv(JJ, C.pinv_tol*norm(JJ))*Y;
    Xi = Xi + reshape(x(1:6*n), 6, n);  xst = xst + x(6*n+(1:6));
    if norm(x) < C.tol_step, break; end
end
info.rms = info.rms(1:it);  info.iters = it;
end
