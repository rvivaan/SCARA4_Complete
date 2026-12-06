function write_cube_stl(fn, a)
%WRITE_CUBE_STL  Write an ASCII STL cube of edge length a [m].
V = a*[0 0 0;1 0 0;1 1 0;0 1 0;0 0 1;1 0 1;1 1 1;0 1 1] - a/2;
F = [1 3 2;1 4 3;5 6 7;5 7 8;1 2 6;1 6 5;2 3 7;2 7 6;3 4 8;3 8 7;4 1 5;4 5 8];
fid = fopen(fn, 'w'); fprintf(fid, 'solid cube\n');
for i = 1:size(F,1)
    p = V(F(i,:),:); nv = cross(p(2,:)-p(1,:), p(3,:)-p(1,:)); nv = nv/norm(nv);
    fprintf(fid, ' facet normal %g %g %g\n  outer loop\n', nv);
    fprintf(fid, '   vertex %g %g %g\n', p');
    fprintf(fid, '  endloop\n endfacet\n');
end
fprintf(fid, 'endsolid cube\n'); fclose(fid);
end
