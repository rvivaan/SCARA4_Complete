function [Y, rho] = s4_gmr(G, Xin, iIn, iOut)
%S4_GMR  Gaussian mixture regression, paper Eq. (22)-(24):
%   y = sum_k rho_k(x) (H_k x + a_k),  H_k = S_yx S_xx^-1,  a_k = mu_y - H_k mu_x
%   Xin : N x dIn inputs. Returns Y (N x dOut) and the weights rho (N x K).
N = size(Xin, 1); K = numel(G.alpha);
LP = zeros(N, K); Y = zeros(N, numel(iOut));
for k = 1:K
    LP(:,k) = log(G.alpha(k)) + s4_gmm_logpdf(Xin, G.mu(iIn,k), G.Sigma(iIn,iIn,k));
end
mx = max(LP, [], 2); rho = exp(LP - mx); rho = rho./sum(rho, 2);       % rho_k(q)
for k = 1:K
    Hk = G.Sigma(iOut,iIn,k)/G.Sigma(iIn,iIn,k);                       % H_k
    ak = G.mu(iOut,k) - Hk*G.mu(iIn,k);                                  % a_k
    Y  = Y + rho(:,k).*(Xin*Hk' + ak');                                 % Eq. (24)
end
end
