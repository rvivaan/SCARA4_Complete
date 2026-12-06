function W = hat3(w)
%HAT3  Skew-symmetric matrix of w (paper Eq. 2).
W = [0 -w(3) w(2); w(3) 0 -w(1); -w(2) w(1) 0];
end
