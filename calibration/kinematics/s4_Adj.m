function A = s4_Adj(T)
%S4_ADJ  Adjoint of T in SE(3) (6x6), twist order [w; v].
R = T(1:3,1:3); p = T(1:3,4);
A = [R, zeros(3); s4_skew(p)*R, R];
end
