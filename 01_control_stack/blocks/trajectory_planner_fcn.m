function [q_ref, qd_ref, done] = trajectory_planner_fcn(t, xyz_tgt, P)
%TRAJECTORY_PLANNER_FCN  Inverse kinematics + synchronised quintic trajectory (MAX32690, 1 kHz).
%   q = [q1; z; q2; q3]: q1 = absolute angle of Arm 1 from +x, z = platform offset
%   from the CAD height, q2 = elbow angle, q3 = J3 angle (tool angle = q1+q2+q3).
%   At the CAD pose q = [16.71 deg; 0; -55.26 deg; 0].
%   When the target changes: IK -> goal qg, move time
%       T = max(0.05, max_i 1.875 D_i/vmax_i, max_i sqrt(5.7735 D_i/amax_i))
%   so no joint exceeds its velocity / acceleration limit; all joints start and
%   stop together. Quintic s(tau) = 10 tau^3 - 15 tau^4 + 6 tau^5 (zero velocity and
%   acceleration at both ends). Outputs position AND velocity (feed-forward for
%   the motor loop). done = 1 after T + T_settle.
%#codegen
persistent qs qg t0 T last
if isempty(qs)
    qs = P.q_home; qg = P.q_home; t0 = 0; T = 0; last = P.xyz_home;
end
if norm(xyz_tgt - last) > 1e-9
    tau0 = min(1, max(0, (t - t0)/max(T, 1e-9)));
    qs = qs + (qg - qs)*(10*tau0^3 - 15*tau0^4 + 6*tau0^5);   % start from the current reference
    qg = scara4_ik(xyz_tgt, P);  t0 = t;  last = xyz_tgt;
    d  = abs(qg - qs);
    T  = max([0.05; 1.875*d./P.vmax; sqrt(5.7735*d./P.amax)]);
end
if T > 0
    tau = min(1, max(0, (t - t0)/T));
    sd  = (30*tau^2 - 60*tau^3 + 30*tau^4)/T;
else
    tau = 1;  sd = 0;                           % no move commanded yet
end
s   = 10*tau^3 - 15*tau^4 + 6*tau^5;
q_ref  = qs + (qg - qs)*s;
qd_ref = (qg - qs)*sd;
done = double((t - t0) >= (T + P.T_settle));
end

function q = scara4_ik(p, P)
% Elbow branch P.elbow; J3 keeps the tool orientation P.phi3_des.
c3 = cos(P.phi3_des);  s3 = sin(P.phi3_des);
dx = p(1) - P.J1xy(1) - (c3*P.tool_off(1) - s3*P.tool_off(2));
dy = p(2) - P.J1xy(2) - (s3*P.tool_off(1) + c3*P.tool_off(2));
D  = (dx^2 + dy^2 - P.L1^2 - P.L2^2)/(2*P.L1*P.L2);
D  = min(1, max(-1, D));
q2 = P.elbow*acos(D);
q1 = atan2(dy, dx) - atan2(P.L2*sin(q2), P.L1 + P.L2*cos(q2));
q1 = q1 + 2*pi*round((P.q_home(1) - q1)/(2*pi));    % keep q1 continuous with home
q3 = P.phi3_des - q1 - q2;
q3 = q3 + 2*pi*round((P.q_home(4) - q3)/(2*pi));
q  = [q1; p(3); q2; q3];
end
