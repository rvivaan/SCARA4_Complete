function [E, Om] = s4_residuals(Q, Pm, P0, mdl)
%S4_RESIDUALS  Stage 3 training targets, paper Eq. (42):
%   eps_j = [ log( Omega_j * g(q_j)^-1 ) ]^v,  Omega_j from the SVD pose estimate.
m = size(Q, 1); E = zeros(m, 6); Om = zeros(4, 4, m);
for j = 1:m
    Om(:,:,j) = s4_arun(P0, Pm(:,:,j));
    E(j,:) = s4_log(Om(:,:,j)/s4_fk(mdl.XI, mdl.M, Q(j,:)))';
end
end
