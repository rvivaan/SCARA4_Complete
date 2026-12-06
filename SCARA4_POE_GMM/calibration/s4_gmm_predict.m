function xi = s4_gmm_predict(gm, q)
%S4_GMM_PREDICT  xi_g(q) (6x1): the non-geometric correction twist of Eq. (17).
%   The GMM works on standardised data [eps; q]; this undoes the scaling.
qs = (q(:)' - gm.muX(7:10))./gm.sdX(7:10);
ys = s4_gmr(gm.G, qs, 7:10, 1:6);
xi = (ys.*gm.sdX(1:6) + gm.muX(1:6))';
end
