function Theta = arun_svd(P0, P)
%ARUN_SVD  Least-squares pose with P ~ R*P0 + t   (paper Eqs. 37-41).
c0 = mean(P0,1);  c = mean(P,1);
H = (P0 - c0).'*(P - c);
[U, ~, V] = svd(H);
R = V*diag([1 1 sign(det(V*U.'))])*U.';
Theta = [R, c.' - R*c0.'; 0 0 0 1];
end
