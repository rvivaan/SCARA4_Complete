function g = poe_fk(Xi, xst, q)
%POE_FK  g = e^{xi1 q1} ... e^{xin qn} e^{xi_st}   (paper Eq. 4).
g = eye(4);
for i = 1:numel(q), g = g*exp_twist(Xi(:,i), q(i)); end
g = g*exp_twist(xst, 1);
end
