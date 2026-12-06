function gm = s4_gmm_train(Q, Pm, P0, mdl, E, C)
%S4_GMM_TRAIN  Stage 3: train the GMM on theta = [eps; q] (paper Eq. (43)).
%   The number of components K is chosen by k-fold cross-validation on the
%   marker position error (the paper fixes K = 7; with few poses that overfits).
X = [E, Q];
muX = mean(X, 1); sdX = std(X, 0, 1); sdX(sdX < 1e-12) = 1;
Xs = (X - muX)./sdX;
m = size(Q, 1);
opt = struct('reg', C.gmmReg, 'restarts', C.gmmRestarts, 'maxIter', C.gmmMaxIter, 'tol', 1e-6);
cvErr0 = markerErr(1:m, []);                         % error without any GMM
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
            e(te) = markerErr(te, struct('G', Gk, 'muX', muX, 'sdX', sdX));
        end
        cvErr(a) = mean(e);
    end
    [~, ib] = min(cvErr); Kbest = Ks(ib);
end
G = s4_gmm_fit(Xs, Kbest, opt);
gm = struct('G', G, 'muX', muX, 'sdX', sdX, 'K', Kbest, 'Ks', Ks, ...
            'cvErr', cvErr, 'cvErr0', mean(cvErr0));
if ~isnan(cvErr(1)) && min(cvErr) >= mean(cvErr0)
    warning('s4:gmm', ['Cross-validation: the GMM does not beat the plain model ' ...
        '(%.3f vs %.3f mm). Collect more poses.'], min(cvErr)*1e3, mean(cvErr0)*1e3);
end
    function eOut = markerErr(idxIn, gIn)
        % (nested: names chosen so nothing is shared with the parent by accident)
        eOut = zeros(numel(idxIn), 1); mdlTmp = mdl; mdlTmp.gmm = gIn;
        for tt = 1:numel(idxIn)
            jj = idxIn(tt);
            Pp = s4_points(s4_model_fk(mdlTmp, Q(jj,:)), P0);
            eOut(tt) = mean(sqrt(sum((Pp - Pm(:,:,jj)).^2, 1)));
        end
    end
end
