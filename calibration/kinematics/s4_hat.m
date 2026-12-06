function T = s4_hat(xi)
%S4_HAT  Twist xi = [w; v] (6x1) -> 4x4 element of se(3), paper Eq. (1).
T = zeros(4);
T(1:3,1:3) = s4_skew(xi(1:3));
T(1:3,4)   = xi(4:6);
end
