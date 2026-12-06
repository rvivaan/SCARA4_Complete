function tr = s4_make_traj(CT, WP, dwell, finalHold)
%S4_MAKE_TRAJ  Synchronised quintic joint trajectory through waypoints (rows of WP).
%   Every segment: s = 10t^3 - 15t^4 + 6t^5; all axes share the segment time
%   T = max(1.875|D|/VMAX, sqrt(5.77|D|/AMAX), 0.2 s). dwell(k) is the pause after
%   waypoint k+1 (scalar = same for all). Firmware trajectory.c is identical.
Tc = 1/CT.F_CTRL; nW = size(WP, 1);
if isscalar(dwell), dwell = dwell*ones(1, nW-1); end
nd0 = round(0.2/Tc);
q = repmat(WP(1,:), nd0, 1); qd = zeros(nd0, 4); seg = zeros(nd0, 1);
for k = 1:nW-1
    D = WP(k+1,:) - WP(k,:);
    T = max([abs(D)*1.875./CT.VMAX, sqrt(abs(D)*5.7735./CT.AMAX), 0.2]);
    n = ceil(T/Tc); T = n*Tc; s = (1:n)'*Tc/T;
    pp = 10*s.^3 - 15*s.^4 + 6*s.^5;
    pd = (30*s.^2 - 60*s.^3 + 30*s.^4)/T;
    nh = round(dwell(k)/Tc); if k == nW-1, nh = round(finalHold/Tc); end
    q   = [q;  WP(k,:) + pp*D;  repmat(WP(k+1,:), nh, 1)];   %#ok<AGROW>
    qd  = [qd; pd*D;            zeros(nh, 4)];               %#ok<AGROW>
    seg = [seg; k*ones(n, 1);   -k*ones(nh, 1)];             %#ok<AGROW>
end
tr = struct('q', q, 'qd', qd, 'seg', seg, 't', (0:size(q,1)-1)'*Tc, 'Tc', Tc);
end
