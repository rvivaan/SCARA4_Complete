function [q, info] = s4_ik(mdl, R, p, yaw, qInit)
%S4_IK  Inverse kinematics of ANY model (nominal, POE-P, augmented POE-P-GMM).
%   Newton iterations on [tool-tip position; tool yaw], started from the analytic
%   nominal solution. This is how the calibrated model is used to move the robot.
if nargin < 5 || isempty(qInit), qInit = s4_ik_nominal(R, p, yaw); end
q = qInit(:)'; h = 1e-7; p = p(:);
for it = 1:30
    r = res(q);
    if norm(r) < 1e-10, break; end
    Jn = zeros(4);
    for k = 1:4
        dq = zeros(1,4); dq(k) = h;
        Jn(:,k) = (res(q + dq) - res(q - dq))/(2*h);
    end
    q = q - (Jn\r)';
end
info.iterations = it;
info.residual = norm(res(q));
    function rOut = res(qq)
        gq = s4_model_fk(mdl, qq);
        rOut = [gq(1:3,4) - p; s4_wrap(atan2(gq(2,1), gq(1,1)) - yaw)];
    end
end
