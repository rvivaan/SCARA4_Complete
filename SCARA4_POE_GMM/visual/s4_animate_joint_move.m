function s4_animate_joint_move(h, XI, qa, qb, nF, frameFcn)
%S4_ANIMATE_JOINT_MOVE  Smooth (quintic) joint-space animation from qa to qb.
for k = 1:nF
    s = k/nF; s = 10*s^3 - 15*s^4 + 6*s^5;
    s4_set_pose(h, XI, qa + s*(qb - qa));
    if nargin > 5 && ~isempty(frameFcn), frameFcn(); else, drawnow limitrate; end
end
end
