function G = s4_gmm_fit(X, K, opt)
%S4_GMM_FIT  Fit a K-component Gaussian mixture with Expectation-Maximisation
%   (paper Eq. (19)-(21), EM as in ref. [20]). No Statistics Toolbox needed.
%   X : N x D data;  opt.reg, opt.restarts, opt.maxIter, opt.tol
%   G.alpha (1xK), G.mu (DxK), G.Sigma (DxDxK), G.ll (log-likelihood)
[n, D] = size(X); best = [];
for r = 1:opt.restarts
    idx = zeros(1, K); idx(1) = randi(n);                      % k-means++ seeding
    d2 = sum((X - X(idx(1),:)).^2, 2);
    for k = 2:K
        if sum(d2) <= 0, idx(k) = randi(n);
        else, idx(k) = find(cumsum(d2)/sum(d2) >= rand, 1, 'first'); end
        d2 = min(d2, sum((X - X(idx(k),:)).^2, 2));
    end
    mu = X(idx, :)';
    Sig = repmat(cov(X) + opt.reg*eye(D), [1 1 K]);
    a = ones(1, K)/K; llOld = -inf;
    for it = 1:opt.maxIter
        LP = zeros(n, K);                                         % E-step
        for k = 1:K, LP(:,k) = log(a(k)) + s4_gmm_logpdf(X, mu(:,k), Sig(:,:,k)); end
        mx = max(LP, [], 2); lse = mx + log(sum(exp(LP - mx), 2));
        Rs = exp(LP - lse); ll = sum(lse);
        Nk = sum(Rs, 1) + 1e-10;                                  % M-step
        a = Nk/n;
        mu = (X'*Rs)./Nk;
        for k = 1:K
            Xc = X - mu(:,k)';
            Sig(:,:,k) = (Xc.*Rs(:,k))'*Xc/Nk(k) + opt.reg*eye(D);
        end
        if ll - llOld < opt.tol*abs(ll), break; end
        llOld = ll;
    end
    if isempty(best) || ll > best.ll
        best = struct('K', K, 'alpha', a, 'mu', mu, 'Sigma', Sig, 'll', ll, 'iter', it);
    end
end
G = best;
end
