function [V, F] = s4_prim_extrude(xy, z0, z1)
%S4_PRIM_EXTRUDE  Closed prism from a convex CCW outline xy (n x 2), z0..z1. Triangles.
n = size(xy, 1); c = mean(xy, 1);
V = [xy, z0*ones(n,1); xy, z1*ones(n,1); c, z0; c, z1];
i1 = (1:n)'; i2 = [2:n, 1]';
F = [i1, i2, n+i2;  i1, n+i2, n+i1;  i2, i1, (2*n+1)*ones(n,1);  n+i1, n+i2, (2*n+2)*ones(n,1)];
end
