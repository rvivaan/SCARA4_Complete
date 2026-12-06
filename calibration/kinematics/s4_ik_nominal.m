function [q, ok] = s4_ik_nominal(R, p, yaw)
%S4_IK_NOMINAL  Analytic SCARA inverse kinematics of the NOMINAL model.
%   p   : target tool-tip position (3x1, world) [m]
%   yaw : tool yaw angle (world) [rad]
%   q   : [J1 Z J2 J3] relative to home; same elbow side as the home pose.
p = p(:); c = cos(yaw); s = sin(yaw);
pJ3 = p(1:2) - [c -s; s c]*R.tipXY;
dv = pJ3 - R.pJ1(1:2);
c2 = (dv'*dv - R.L1^2 - R.L2^2)/(2*R.L1*R.L2);
ok = abs(c2) <= 1;
c2 = max(min(c2, 1), -1);
g2 = sign(R.q0_geom(3))*acos(c2);
g1 = atan2(dv(2), dv(1)) - atan2(R.L2*sin(g2), R.L1 + R.L2*cos(g2));
q = zeros(1, 4);
q(1) = s4_wrap(g1 - R.q0_geom(1));
q(2) = p(3) - R.tipZ;
q(3) = s4_wrap(g2 - R.q0_geom(3));
q(4) = s4_wrap(yaw - R.yaw0 - q(1) - q(3));
end
