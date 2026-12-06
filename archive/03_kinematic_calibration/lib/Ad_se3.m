function A = Ad_se3(g)
%AD_SE3  6x6 adjoint of g for twists ordered [w; v].
R = g(1:3,1:3);  p = g(1:3,4);
A = [R, zeros(3); hat3(p)*R, R];
end
