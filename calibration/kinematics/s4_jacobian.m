function J = s4_jacobian(XI, M, q)
%S4_JACOBIAN  Identification Jacobian, paper Eq. (12)-(15):
%   [dg g^-1]^v = J * [d xi_1; ...; d xi_n; d xi_st]      (6 x 6n+6)
%   J_i  = Ad(e^{xi1 q1}...e^{xi_{i-1} q_{i-1}}) * Y_i
%   J_st = Ad(e^{xi1 q1}...e^{xin qn})  for a left perturbation M <- e^{d xi_st} M
n = size(XI, 2); J = zeros(6, 6*n + 6); G = eye(4);
for i = 1:n
    J(:, 6*i-5:6*i) = s4_Adj(G)*s4_Y(XI(:,i), q(i));
    G = G*s4_exp(XI(:,i)*q(i));
end
J(:, 6*n+1:6*n+6) = s4_Adj(G);
end
