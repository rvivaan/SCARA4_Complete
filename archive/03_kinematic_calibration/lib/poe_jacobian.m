function J = poe_jacobian(Xi, xst, q)
%POE_JACOBIAN  6 x (6n+6) error Jacobian [J1 ... Jn Jst]   (paper Eqs. 10, 12, 15).
n = numel(q);  J = zeros(6, 6*n + 6);  g = eye(4);
for i = 1:n
    J(:, 6*(i-1)+(1:6)) = Ad_se3(g)*A_matrix(Xi(:,i), q(i));
    g = g*exp_twist(Xi(:,i), q(i));
end
J(:, 6*n+(1:6)) = Ad_se3(g)*A_matrix(xst, 1);
end
