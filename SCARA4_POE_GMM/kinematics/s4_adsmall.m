function A = s4_adsmall(xi)
%S4_ADSMALL  Small adjoint ad(xi) (6x6) of a twist [w; v]. Equals Psi in paper Eq. (11).
W = s4_skew(xi(1:3)); V = s4_skew(xi(4:6));
A = [W, zeros(3); V, W];
end
