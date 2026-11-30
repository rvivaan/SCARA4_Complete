function alpha = mechanics4_fcn(Tm, theta, omega, t, P)
%MECHANICS4_FCN  Rigid-body dynamics of the 4-DOF SCARA, reflected to the 5 motor shafts.
%   Axes: 1 J1, 2 Z, 3 J2, 4 J3, 5 pump.  Joints q = theta(1:4)./P.N.
%   Bodies from the CAD: B1 = column + z_carriage (J1), B2 = Arm 2 (J2), B3 = tool (J3).
%   All revolute axes vertical -> planar dynamics (q1,q2,q3) decoupled from Z.
%   Absolute angles phi = T*[q1;q2;q3]:
%     D_ij = alpha_ij cos(phi_j-phi_i) - beta_ij sin(phi_j-phi_i) + delta_ij Ic_i
%     h_i  = sum_j (-alpha_ij sin(.) - beta_ij cos(.)) phidot_j^2,  M = T'DT, c = T'h
%   Z (leadscrew efficiency eta):
%     (m_z + eta N^2 Jm) zdd = eta N (Tm - Bm N zd) - m_z g - friction
%   t is used only for the test disturbance P.dist.
%#codegen
q  = theta(1:4)./P.N;  qd = omega(1:4)./P.N;
ip = [1 3 4];  T = [1 0 0; 1 1 0; 1 1 1];
ph = T*q(ip);  phd = T*qd(ip);
D = zeros(3);  h = zeros(3,1);
for i = 1:3
    for j = 1:3
        th = ph(j) - ph(i);
        D(i,j) = P.alpha(i,j)*cos(th) - P.beta(i,j)*sin(th);
        h(i)   = h(i) + (-P.alpha(i,j)*sin(th) - P.beta(i,j)*cos(th))*phd(j)^2;
    end
    D(i,i) = D(i,i) + P.Ic(i);
end
Np = P.N(ip);
M  = T.'*D*T + diag(Np.^2 .* P.Jm(ip));
c  = T.'*h;
fr  = P.Bj.*qd + P.Fc.*tanh(qd./P.v_eps);
dist = zeros(4,1);
if t >= P.dist.t0 && t < P.dist.t0 + P.dist.T
    dist = P.dist.tau(:);                        % external joint load (test knock)
end
tau = P.N.*Tm(1:4) - P.N.^2.*P.Bm(1:4).*qd - fr + dist;
alpha = zeros(5,1);
alpha(ip) = Np.*(M \ (tau(ip) - c));
Nz = P.N(2);  e = P.eta_z;
zdd = (e*Nz*(Tm(2) - P.Bm(2)*Nz*qd(2)) - P.m_z*P.g - fr(2) + dist(2)) / (P.m_z + e*Nz^2*P.Jm(2));
alpha(2) = Nz*zdd;
T_load = P.Fp*P.lead_p/(2*pi)*tanh(omega(5)/0.5);
alpha(5) = (Tm(5) - P.Bm(5)*omega(5) - T_load)/(P.Jm(5) + P.Jp);
end
