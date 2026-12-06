function P = s4_points(g, P0)
%S4_POINTS  Transform tool-frame points P0 (3 x s) to the base frame, Eq. (25).
P = g(1:3,1:3)*P0 + g(1:3,4);
end
