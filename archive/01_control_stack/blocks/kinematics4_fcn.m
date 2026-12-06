function [xyz_act, xyz_ref, err_xy_mm, pts] = kinematics4_fcn(theta, q_ref, P)
%KINEMATICS4_FCN  Forward kinematics (actual and reference) + nozzle tracking error.
%   pts = [J1 J2 J3 tool] xy positions (2x4, m) of the actual arm, for animation.
%#codegen
q = theta(1:4)./P.N;
[xyz_act, pts] = fk4(q, P);
xyz_ref = fk4(q_ref, P);
err_xy_mm = 1e3*norm(xyz_act(1:2) - xyz_ref(1:2));
end

function [p, pts] = fk4(q, P)
f1 = q(1);  f2 = q(1) + q(3);  f3 = f2 + q(4);
j1 = P.J1xy(:);
j2 = j1 + P.L1*[cos(f1); sin(f1)];
j3 = j2 + P.L2*[cos(f2); sin(f2)];
tp = j3 + [cos(f3) -sin(f3); sin(f3) cos(f3)]*P.tool_off(:);
p  = [tp; q(2)];
pts = [j1 j2 j3 tp];
end
