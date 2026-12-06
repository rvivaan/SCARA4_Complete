function W = s4_skew(w)
%S4_SKEW  3x3 skew-symmetric (cross-product) matrix of w, paper Eq. (2).
W = [ 0    -w(3)  w(2);
      w(3)  0    -w(1);
     -w(2)  w(1)  0   ];
end
