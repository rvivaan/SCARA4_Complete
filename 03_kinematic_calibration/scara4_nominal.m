function [Xi, xst, jtype] = scara4_nominal(C)
%SCARA4_NOMINAL  Nominal POE model of the 4-DOF SCARA from the CAD (paper Eqs. 1-4).
%   Base frame = SolidWorks assembly frame; all axes vertical (+Z); q = 0 is the CAD pose.
%   Twists: revolute [w; -w x r], prismatic [0; v].
z = [0;0;1];
r1 = [C.J1(:); 0];  r2 = [C.J2(:); 0];  r3 = [C.J3(:); 0];
Xi = [ [z; -cross(z, r1)], [zeros(3,1); z], [z; -cross(z, r2)], [z; -cross(z, r3)] ];
jtype = {'R','P','R','R'};
M = [eye(3), [C.J3(:); C.tool_z]; 0 0 0 1];
xst = log_se3(M);
end
