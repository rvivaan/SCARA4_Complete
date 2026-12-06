function C = s4_vial_centers(J)
%S4_VIAL_CENTERS  xy centres of the 3x3 rack (2 x 9), numbered row by row.
[gx, gy] = meshgrid(-1:1, 1:-1:-1);
C = J.rackCenter + J.pitch*[gx(:)'; gy(:)'];
C = C(:, [1 4 7 2 5 8 3 6 9]);
end
