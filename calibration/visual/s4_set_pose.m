function s4_set_pose(h, XI, q)
%S4_SET_POSE  Move the drawn robot to joint values q using the twists XI.
[~, T] = s4_fk(XI, eye(4), q);
for i = 1:4, set(h.tf(i), 'Matrix', T(:,:,i)); end
end
