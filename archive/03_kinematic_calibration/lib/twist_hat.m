function T = twist_hat(xi)
%TWIST_HAT  4x4 se(3) matrix of the twist xi = [w; v] (paper Eq. 1).
T = zeros(4);  T(1:3,1:3) = hat3(xi(1:3));  T(1:3,4) = xi(4:6);
end
