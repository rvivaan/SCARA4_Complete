function [gm, E] = s4_gmm_train_single_point(Q, P, P0, mdl, C)
%S4_GMM_TRAIN_SINGLE_POINT  Stage 3 for single-point calibration: GMM on [e; q].
%   e = measured_tip - modelled_tip (3x1) in m; GMR predicts a translation
%   correction added to the modelled tip position.

m = size(Q, 1);
E = zeros(m, 3);
for j = 1:m
    E(j,:) = (P(:,j) - s4_points(s4_fk(mdl.XI, mdl.M, Q(j,:)), P0))';
end

X = [E, Q];
muX = mean(X, 1);
sdX = std(X, 0, 1);
sdX(sdX < 1e-12) = 1;
Xs = (X - muX) ./ sdX;

opt = struct('reg', C.gmmReg, 'restarts', C.gmmRestarts, 'maxIter', C.gmmMaxIter, 'tol', 1e-6);
cvErr0 = tipErr(1:m, []);
if ~isempty(C.Kfixed)
    Ks = C.Kfixed; cvErr = NaN; Kbest = C.Kfixed;
else
    Ks = C.Kcandidates; cvErr = zeros(size(Ks));
    fold = zeros(m, 1); fold(randperm(m)) = mod(0:m-1, C.cvFolds) + 1;
    optCV = opt; optCV.restarts = min(3, opt.restarts);
    for a = 1:numel(Ks)
        e = zeros(m, 1);
        for f = 1:C.cvFolds
            te = find(fold == f);
            Gk = s4_gmm_fit(Xs(fold ~= f, :), Ks(a), optCV);
            e(te) = tipErr(te, struct('G', Gk, 'muX', muX, 'sdX', sdX));
        end
        cvErr(a) = mean(e);
    end
    [~, ib] = min(cvErr); Kbest = Ks(ib);
end

G = s4_gmm_fit(Xs, Kbest, opt);
gm = struct('G', G, 'muX', muX, 'sdX', sdX, 'K', Kbest, 'Ks', Ks, ...
            'cvErr', cvErr, 'cvErr0', mean(cvErr0));
if ~isnan(cvErr(1)) && min(cvErr) >= mean(cvErr0)
    warning('s4:gmmSingle', ['Cross-validation: single-point GMM did not beat plain POE-P ' ...
        '(%.3f vs %.3f mm). Collect more poses.'], min(cvErr)*1e3, mean(cvErr0)*1e3);
end

    function eOut = tipErr(idxIn, gIn)
        eOut = zeros(numel(idxIn), 1);
        mdlTmp = mdl; mdlTmp.gmm = gIn;
        for tt = 1:numel(idxIn)
            jj = idxIn(tt);
            pp = s4_predict_single_point(mdlTmp, Q(jj,:), P0);
            eOut(tt) = norm(pp - P(:,jj));
        end
    end
end
