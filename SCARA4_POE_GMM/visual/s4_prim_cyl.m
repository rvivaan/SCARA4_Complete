function [V, F] = s4_prim_cyl(c, r, z0, z1, n)
%S4_PRIM_CYL  Vertical cylinder, centre c (xy), radius r, from z0 to z1.
if nargin < 5, n = 28; end
t = (0:n-1)'*2*pi/n;
[V, F] = s4_prim_extrude([c(1) + r*cos(t), c(2) + r*sin(t)], z0, z1);
end
