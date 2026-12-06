function [V, F] = s4_prim_sphere(c, r)
%S4_PRIM_SPHERE  Small sphere (for measurement markers).
[x, y, z] = sphere(10);
fv = surf2patch(c(1) + r*x, c(2) + r*y, c(3) + r*z, 'triangles');
V = fv.vertices; F = fv.faces;
end
