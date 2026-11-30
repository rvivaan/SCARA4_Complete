function g = exp_twist(xi, q)
%EXP_TWIST  Exponential map se(3) -> SE(3): g = expm(hat(xi) * q).
if nargin < 2, q = 1; end
g = expm(twist_hat(xi)*q);
end
