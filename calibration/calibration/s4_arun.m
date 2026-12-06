function T = s4_arun(P0, Pa)
%S4_ARUN  Least-squares pose from point pairs (Arun et al. 1987), paper Eq. (37)-(41).
%   P0 : 3 x s points in the tool frame, Pa : 3 x s measured points in the base frame.
%   Returns Omega in SE(3) with Pa ~ Omega * P0.
c0 = mean(P0, 2); ca = mean(Pa, 2);
A  = (P0 - c0)*(Pa - ca)';                 % Eq. (38)
[U, ~, V] = svd(A);                        % Eq. (39)
D  = diag([1 1 sign(det(V*U'))]);          % reflection guard (det = +1)
Rr = V*D*U';                               % Eq. (40)
T  = eye(4); T(1:3,1:3) = Rr; T(1:3,4) = ca - Rr*c0;   % Eq. (41)
end
