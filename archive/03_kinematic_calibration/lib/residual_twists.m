function E = residual_twists(Xi, xst, Q, Theta, frame)
%RESIDUAL_TWISTS  GMM training targets (paper Eq. 42).
%   'base': eps = log(Theta g^-1)  (paper, g* = e^{xi_g} g)
%   'tool': eps = log(g^-1 Theta)  (variant, g* = g e^{xi_g})
m = size(Q,1);  E = zeros(m,6);
for k = 1:m
    g = poe_fk(Xi, xst, Q(k,:).');
    if strcmpi(frame,'base'), E(k,:) = log_se3(Theta{k}/g).';
    else,                     E(k,:) = log_se3(g\Theta{k}).'; end
end
end
