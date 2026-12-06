function mdl = s4_nominal_model(R)
%S4_NOMINAL_MODEL  Nominal POE model of SCARA4 from the CAD geometry.
%   Joint order J1 (revolute), Z (prismatic, up), J2, J3 (revolute), all axes +z.
ez = [0; 0; 1];
XI = zeros(6, 4);
XI(:,1) = [ez; -cross(ez, R.pJ1)];
XI(:,2) = [zeros(3,1); ez];
XI(:,3) = [ez; -cross(ez, R.pJ2)];
XI(:,4) = [ez; -cross(ez, R.pJ3)];
c = cos(R.yaw0); s = sin(R.yaw0);
M = eye(4);
M(1:3,1:3) = [c -s 0; s c 0; 0 0 1];
M(1:3,4)   = [R.pJ3(1:2) + [c -s; s c]*R.tipXY; R.tipZ];
mdl = struct('name', 'Nominal', 'XI', XI, 'M', M, 'gmm', []);
end
