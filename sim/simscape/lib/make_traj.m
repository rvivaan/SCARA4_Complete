function [t, q, qd, qdd] = make_traj(WP, VMAX, AMAX, DWELL, dt)
%MAKE_TRAJ  Synchronised quintic moves between waypoints, with dwells.
nd = round(DWELL/dt);
q = repmat(WP(1,:), nd, 1); qd = zeros(nd,4); qdd = zeros(nd,4);
for k = 1:size(WP,1)-1
    D = WP(k+1,:) - WP(k,:);
    T = max([abs(D)*1.875./VMAX, sqrt(abs(D)*5.7735./AMAX), 0.2]);
    T = ceil(T/dt)*dt; s = (dt:dt:T)'/T;
    p = 10*s.^3 - 15*s.^4 + 6*s.^5;
    pd = (30*s.^2 - 60*s.^3 + 30*s.^4)/T;
    pdd = (60*s - 180*s.^2 + 120*s.^3)/T^2;
    q   = [q;   WP(k,:) + p*D; repmat(WP(k+1,:), nd, 1)];   %#ok<AGROW>
    qd  = [qd;  pd*D;          zeros(nd,4)];                %#ok<AGROW>
    qdd = [qdd; pdd*D;         zeros(nd,4)];                %#ok<AGROW>
end
t = (0:size(q,1)-1)'*dt;
end
