function [V, F] = s4_prim_bar(p1, p2, w, z0, z1, n)
%S4_PRIM_BAR  Arm-shaped bar with round ends between xy points p1 and p2.
if nargin < 6, n = 14; end
a = atan2(p2(2)-p1(2), p2(1)-p1(1)); r = w/2;
t1 = a - pi/2 + (0:n)'*pi/n;  t2 = a + pi/2 + (0:n)'*pi/n;
xy = [p2(1) + r*cos(t1), p2(2) + r*sin(t1); p1(1) + r*cos(t2), p1(2) + r*sin(t2)];
[V, F] = s4_prim_extrude(xy, z0, z1);
end
