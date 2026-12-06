function tr = scara4_make_traj(P, WP, speed)
%SCARA4_MAKE_TRAJ  Synchronised quintic trajectory through waypoints.
%   WP: n x 4 in Simscape joint coordinates, first row = start (home = 0).
%   speed: 0.1..1 scale on VMAX (AMAX scaled by speed^2).
if nargin < 3, speed = 1; end
Tc = 1/P.F_CTRL;  V = P.VMAX*speed;  A = P.AMAX*speed^2;
nd = round(P.DWELL/Tc);
q = repmat(WP(1,:), nd, 1);  qd = zeros(nd, 4);
for k = 1:size(WP,1)-1
    D = WP(k+1,:) - WP(k,:);
    T = max([abs(D)*1.875./V, sqrt(abs(D)*5.7735./A), 0.2]);
    n = ceil(T/Tc);  T = n*Tc;  s = (1:n)'*Tc/T;
    pp = 10*s.^3 - 15*s.^4 + 6*s.^5;
    pd = (30*s.^2 - 60*s.^3 + 30*s.^4)/T;
    nh = nd;  if k == size(WP,1)-1, nh = round(P.FINAL_HOLD/Tc); end
    q  = [q;  WP(k,:) + pp*D;  repmat(WP(k+1,:), nh, 1)];   %#ok<AGROW>
    qd = [qd; pd*D;            zeros(nh, 4)];               %#ok<AGROW>
end
tr.q = q;  tr.qd = qd;  tr.Tc = Tc;  tr.t = (0:size(q,1)-1)'*Tc;
end
