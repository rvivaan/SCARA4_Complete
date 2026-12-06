function R = make_actual_robot4(Xi_n, xst_n, jtype, C)
%MAKE_ACTUAL_ROBOT4  Simulated "real" robot = nominal + geometric errors (replace with measurements).
rs = RandStream('mt19937ar','Seed',C.seed + 100);
R.Xi = Xi_n;
for i = 1:size(Xi_n,2)
    if jtype{i} == 'R'
        w = tilt(Xi_n(1:3,i), C.err.axis_tilt_deg(i), rs);
        r = cross(Xi_n(1:3,i), Xi_n(4:6,i));
        d = randn(rs,3,1);  d(3) = 0;  d = d/norm(d)*C.err.axis_shift_mm(i);
        w = w*(1 + C.err.ratio_err(i));
        R.Xi(:,i) = [w; -cross(w, r + d)];
    else
        v = tilt(Xi_n(4:6,i), C.err.axis_tilt_deg(i), rs);
        R.Xi(:,i) = [zeros(3,1); v*(1 + C.err.ratio_err(i))];
    end
end
M = exp_twist(xst_n);  M(1:3,4) = M(1:3,4) + C.err.tool_shift_mm(:);
M = M*exp_twist([deg2rad(C.err.tool_rot_deg(:)); 0;0;0]);
R.xst = log_se3(M);  R.qoff = C.err.q_offset(:);  R.C = C;
R.reach_max = norm(C.J2 - C.J1) + norm(C.J3 - C.J2);
end

function w = tilt(w0, deg, rs)
w0 = w0/norm(w0);  a = randn(rs,3,1);  a = a - (a.'*w0)*w0;  a = a/norm(a);
w = w0*cosd(deg) + a*sind(deg);
end
