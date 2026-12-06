function [g, T] = s4_fk(XI, M, q)
%S4_FK  POE forward kinematics, paper Eq. (4):  g = e^{xi1 q1} ... e^{xin qn} M.
%   XI : 6 x n twists (columns [w; v]) in the base frame
%   M  : 4x4 tool pose at q = 0
%   T  : 4x4xn, T(:,:,i) = e^{xi1 q1}...e^{xii qi}  (moves link i from its home pose;
%        used to draw the robot)
n = size(XI, 2); G = eye(4); T = zeros(4,4,n);
for i = 1:n
    G = G*s4_exp(XI(:,i)*q(i));
    T(:,:,i) = G;
end
g = G*M;
end
