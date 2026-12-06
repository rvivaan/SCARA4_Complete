function G = gmm_train(Eps, Q, K, reg, max_iter, seed)
%GMM_TRAIN  EM fit of a K-component GMM on theta = [xi_g; q]   (paper Eqs. 18-21, 43).
%   Standardised data, k-means++ start, 'reg' added to every covariance diagonal.
X = [Eps, Q];  G.mu_s = mean(X,1);  G.sd_s = std(X,0,1) + 1e-12;
X = (X - G.mu_s)./G.sd_s;  [m, D] = size(X);  G.no = size(Eps,2);
rs = RandStream('mt19937ar','Seed',seed);
mu = zeros(K,D);  mu(1,:) = X(randi(rs,m),:);
for k = 2:K
    d2 = inf(m,1);
    for j = 1:k-1, d2 = min(d2, sum((X - mu(j,:)).^2, 2)); end
    mu(k,:) = X(find(rand(rs) <= cumsum(d2)/sum(d2), 1), :);
end
S = repmat(cov(X) + reg*eye(D), 1, 1, K);  pk = ones(K,1)/K;  ll0 = -inf;  lp = zeros(m,K);
for it = 1:max_iter
    for k = 1:K
        L = chol(S(:,:,k), 'lower');  z = L\(X - mu(k,:)).';
        lp(:,k) = log(pk(k)) - 0.5*sum(z.^2,1).' - sum(log(diag(L))) - 0.5*D*log(2*pi);
    end
    mx = max(lp,[],2);  ll = sum(mx + log(sum(exp(lp - mx),2)));
    R = exp(lp - mx);  R = R./sum(R,2);  Nk = sum(R,1).' + 1e-10;
    pk = Nk/m;  mu = (R.'*X)./Nk;
    for k = 1:K
        d = X - mu(k,:);  S(:,:,k) = (d.*R(:,k)).'*d/Nk(k) + reg*eye(D);
    end
    if abs(ll - ll0) < 1e-6*abs(ll), break; end
    ll0 = ll;
end
G.pi = pk;  G.mu = mu;  G.S = S;  G.K = K;  G.iters = it;
end
