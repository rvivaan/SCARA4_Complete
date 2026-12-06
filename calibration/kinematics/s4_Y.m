function Y = s4_Y(xi, q)
%S4_Y  Paper Eq. (11):  [ d(e^{xi q}) e^{-xi q} ]^v = Y * d(xi).
%   Y = q * integral_0^1 Ad(exp(s*q*xi)) ds. Computed exactly with a 12x12 matrix
%   exponential. This equals the closed form of Eq. (11) (checked in s4_test_all)
%   and also works for prismatic joints, where Eq. (11) divides by |w| = 0.
B = zeros(12);
B(1:6,1:6)  = q*s4_adsmall(xi);
B(1:6,7:12) = q*eye(6);
E = expm(B);
Y = E(1:6,7:12);
end
