function g = actual_pose4(R, q, dirn)
%ACTUAL_POSE4  True tool pose of the simulated robot: geometric + non-geometric errors.
%   dirn (3x1, +/-1): approach direction of J1, J2, J3 for backlash.
C = R.C;  ng = C.ng;  qa = q(:) + R.qoff;
if ng.enable
    qa(1) = qa(1) + deg2rad(ng.ecc_deg(1))*sin(q(1) + 0.7) + deg2rad(ng.backlash_deg)*dirn(1);
    qa(2) = qa(2) + ng.lead_mm*sin(2*pi*q(2)/8);
    qa(3) = qa(3) + deg2rad(ng.ecc_deg(2))*sin(q(3) + 1.9) + deg2rad(ng.backlash_deg)*dirn(2);
    qa(4) = qa(4) + deg2rad(ng.ecc_deg(3))*sin(q(4) - 0.4) + deg2rad(ng.backlash_deg)*dirn(3);
end
g = poe_fk(R.Xi, R.xst, qa);
if ng.enable
    d = g(1:2,4) - C.J1(:);  r = norm(d);  s = r/R.reach_max;
    ax = [-d(2); d(1); 0]/max(r, 1e-9);
    pv = [C.J1(:); g(3,4)];
    D = exp_twist([ax*deg2rad(ng.tilt_deg)*s; 0;0;0]);  D(1:3,4) = 0;
    T = [eye(3) pv; 0 0 0 1];
    g = T*D/T*g;
    g(3,4) = g(3,4) - ng.droop_mm*s^2;
end
end
