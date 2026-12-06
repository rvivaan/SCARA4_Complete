function xi = s4_log(T)
%S4_LOG  Logarithm SE(3) -> twist xi = [w; v] (inverse of s4_exp).
R = T(1:3,1:3); p = T(1:3,4);
c = (trace(R) - 1)/2;  c = max(min(c, 1), -1);
th = acos(c);
r = [R(3,2)-R(2,3); R(1,3)-R(3,1); R(2,1)-R(1,2)];
if pi - th < 1e-6                    % ~180 deg: recover the axis from R + I
    [Vv, Dv] = eig(R);
    [~, k] = min(abs(diag(Dv) - 1));
    a = real(Vv(:,k)); a = a/norm(a);
    w = a*th;
else
    if th < 1e-3, f = 0.5 + th^2/12; else, f = th/(2*sin(th)); end
    w = f*r;
end
W = s4_skew(w);
if th < 1e-3
    k2 = 1/12 + th^2/720;
else
    k2 = (1/th^2)*(1 - th*sin(th)/(2*(1 - cos(th))));
end
Vinv = eye(3) - 0.5*W + k2*(W*W);
xi = [w; Vinv*p];
end
