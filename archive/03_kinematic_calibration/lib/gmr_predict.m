function xi_g = gmr_predict(G, q)
%GMR_PREDICT  xi_g(q) = sum_k h_k(q) (H_k q + b_k)   (paper Eqs. 22-24).
no = G.no;  qs = (q(:).' - G.mu_s(no+1:end))./G.sd_s(no+1:end);
lh = zeros(G.K,1);  out = zeros(G.K,no);
for k = 1:G.K
    Sqq = G.S(no+1:end,no+1:end,k);  Seq = G.S(1:no,no+1:end,k);
    d = (qs - G.mu(k,no+1:end)).';
    lh(k) = log(G.pi(k)) - 0.5*(d.'*(Sqq\d)) - 0.5*log(det(Sqq));
    out(k,:) = G.mu(k,1:no) + (Seq*(Sqq\d)).';
end
h = exp(lh - max(lh));  h = h/sum(h);
xi_g = ((h.'*out).*G.sd_s(1:no) + G.mu_s(1:no)).';
end
