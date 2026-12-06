function lp = s4_gmm_logpdf(X, mu, S)
%S4_GMM_LOGPDF  Log of the Gaussian density, paper Eq. (20), for the rows of X.
D = size(X, 2);
[L, p] = chol(S, 'lower');
if p ~= 0
    L = chol(S + 1e-9*trace(S)/D*eye(D), 'lower');
end
Z  = L \ (X - mu(:)')';
lp = -0.5*sum(Z.^2, 1)' - sum(log(diag(L))) - 0.5*D*log(2*pi);
end
