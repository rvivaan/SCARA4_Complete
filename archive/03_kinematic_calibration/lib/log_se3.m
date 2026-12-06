function xi = log_se3(g)
%LOG_SE3  Matrix logarithm SE(3) -> se(3), returned as [w; v].
R = g(1:3,1:3);  p = g(1:3,4);
th = acos(min(1, max(-1, (trace(R) - 1)/2)));
if th < 1e-9
    xi = [0;0;0; p];
elseif th > pi - 1e-3
    L = real(logm(g));  xi = [L(3,2); L(1,3); L(2,1); L(1:3,4)];
else
    W = th/(2*sin(th))*(R - R.');
    Vi = eye(3) - W/2 + (1/th^2)*(1 - th*sin(th)/(2*(1 - cos(th))))*(W*W);
    xi = [W(3,2); W(1,3); W(2,1); Vi*p];
end
end
