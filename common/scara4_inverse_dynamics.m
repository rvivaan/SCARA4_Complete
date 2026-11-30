function [Tm, tau_j, info] = scara4_inverse_dynamics(q, qd, qdd, P, Fext)
%SCARA4_INVERSE_DYNAMICS  Motor torques needed for a joint state (axes J1, Z, J2, J3).
%   q, qd, qdd : 4x1 joint position / velocity / acceleration [rad; m; rad; rad]
%   Fext       : optional 3x1 external force on the nozzle tip [N] (base frame)
%   Tm         : 4x1 motor torques [N m]  (includes rotor inertia, friction,
%                gravity on Z, leadscrew efficiency, reflection through N)
%   tau_j      : 4x1 joint torques/force before the transmission [N m; N; N m; N m]
%   Same equations as mechanics4_fcn (forward dynamics), solved the other way.
if nargin < 5, Fext = zeros(3,1); end
q = q(:); qd = qd(:); qdd = qdd(:);
ip = [1 3 4];  T = [1 0 0; 1 1 0; 1 1 1];
ph = T*q(ip);  phd = T*qd(ip);  phdd = T*qdd(ip);
D = zeros(3);  h = zeros(3,1);
for i = 1:3
    for j = 1:3
        th = ph(j) - ph(i);
        D(i,j) = P.alpha(i,j)*cos(th) - P.beta(i,j)*sin(th);
        h(i)   = h(i) + (-P.alpha(i,j)*sin(th) - P.beta(i,j)*cos(th))*phd(j)^2;
    end
    D(i,i) = D(i,i) + P.Ic(i);
end
tau_p = T.'*(D*phdd + h);                       % planar joint torques (J1, J2, J3)

% External tip force -> joint torques (J^T F), planar part
f1 = ph(1);  f2 = ph(2);  f3 = ph(3);
j1 = P.J1xy(:);
j2 = j1 + P.L1*[cos(f1); sin(f1)];
j3 = j2 + P.L2*[cos(f2); sin(f2)];
tip = j3 + [cos(f3) -sin(f3); sin(f3) cos(f3)]*P.tool_off(:);
cr = @(r) r(1)*Fext(2) - r(2)*Fext(1);          % z-moment of F about a point
tau_ext = [cr(tip - j1); Fext(3); cr(tip - j2); cr(tip - j3)];   % external load the joints must resist

tau_j = zeros(4,1);
tau_j(ip) = tau_p;
tau_j(2)  = P.m_z*(qdd(2) + P.g);               % lift the Z load
fr = P.Bj.*qd + P.Fc.*tanh(qd./P.v_eps);         % friction (static breakaway: add P.Fc separately)
tau_j = tau_j + fr - tau_ext;                    % M qdd + h + friction = tau + J^T F

% Reflect to the motors: rotor inertia + damping + transmission (+ leadscrew efficiency)
eta = [1; P.eta_z; 1; 1];
Tm = tau_j./(P.N.*eta) + P.Jm(1:4).*P.N.*qdd + P.Bm(1:4).*P.N.*qd;
info.M = T.'*D*T;  info.tip = tip;
end
