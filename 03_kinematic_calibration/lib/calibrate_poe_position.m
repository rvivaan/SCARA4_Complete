function [Xi, xst, info] = calibrate_poe_position(Xi, xst, Q, Pm, P0, C)
%CALIBRATE_POE_POSITION  STAGE 2 (POE-P): identification with ONLY position data (paper Eqs. 25-35).
%   Y = p_meas - p_nom = [-p^, I3] J x ; x by pseudo-inverse (redundant SCARA parameters).
m = size(Q,1);  n = size(Q,2);  s = size(P0,1);
info.rms = zeros(C.max_iter,1);
for it = 1:C.max_iter
    Y = zeros(3*m*s,1);  JJ = zeros(3*m*s, 6*n+6);  r = 0;
    for k = 1:m
        g = poe_fk(Xi, xst, Q(k,:).');  J = poe_jacobian(Xi, xst, Q(k,:).');
        for j = 1:s
            p = g*[P0(j,:).'; 1];  p = p(1:3);
            Y(r+(1:3)) = Pm{k}(j,:).' - p;
            JJ(r+(1:3),:) = [-hat3(p), eye(3)]*J;
            r = r + 3;
        end
    end
    info.rms(it) = sqrt(mean(Y.^2));
    x = pinv(JJ, C.pinv_tol*norm(JJ))*Y;
    Xi = Xi + reshape(x(1:6*n), 6, n);  xst = xst + x(6*n+(1:6));
    if norm(x) < C.tol_step, break; end
end
info.rms = info.rms(1:it);  info.iters = it;  info.rank = rank(JJ, 1e-6*norm(JJ));
end
