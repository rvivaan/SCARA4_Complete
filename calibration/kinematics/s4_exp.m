function T = s4_exp(xi)
%S4_EXP  Exponential map se(3) -> SE(3) for a twist xi = [w; v] (closed form).
%   Works for rotations (w ~= 0) and pure translations (w = 0, prismatic joints).
w = xi(1:3); v = xi(4:6); w = w(:); v = v(:);
th = norm(w);
T = eye(4);
if th < 1e-12
    T(1:3,4) = v;
    return
end
W = s4_skew(w);
if th < 1e-4                         % Taylor series: avoids cancellation
    A = 1 - th^2/6;  B = 0.5 - th^2/24;  C = 1/6 - th^2/120;
else
    A = sin(th)/th;  B = (1 - cos(th))/th^2;  C = (th - sin(th))/th^3;
end
T(1:3,1:3) = eye(3) + A*W + B*(W*W);
T(1:3,4)   = (eye(3) + B*W + C*(W*W))*v;
end
