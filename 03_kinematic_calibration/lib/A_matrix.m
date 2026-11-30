function A = A_matrix(xi, q)
%A_MATRIX  A_i with [d(e^{xi q}) e^{-xi q}]^vee = A_i d(xi)   (paper Eq. 11).
%   Revolute twists: closed form of Eq. 11. Prismatic twists (||w|| = 0) and very
%   small rotations (e.g. xi_st with q = 1): the same series evaluated exactly with
%   one 12x12 matrix exponential.
O = ad_small(xi);  nw = norm(xi(1:3));  th = nw*q;
if abs(th) > 1e-2
    c1 = (4 - th*sin(th) - 4*cos(th))/(2*nw^2);
    c2 = (4*th - 5*sin(th) + th*cos(th))/(2*nw^3);
    c3 = (2 - th*sin(th) - 2*cos(th))/(2*nw^4);
    c4 = (2*th - 3*sin(th) + th*cos(th))/(2*nw^5);
    O2 = O*O;
    A = q*eye(6) + c1*O + c2*O2 + c3*O2*O + c4*O2*O2;
else
    E = expm([O*q, eye(6); zeros(6), zeros(6)]);
    A = q*E(1:6, 7:12);
end
end
