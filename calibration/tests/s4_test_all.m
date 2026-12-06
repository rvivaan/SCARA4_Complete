function ok = s4_test_all()
%S4_TEST_ALL  Self-tests of the maths (run before trusting any result).
fprintf('Running SCARA4 self-tests ...\n'); rng(7); ok = true;
S = s4_params(); nom = s4_nominal_model(S.R);
% 1. exp/log round trip
xi = [0.3*randn(3,1); 0.2*randn(3,1)];
ok = check('exp/log round trip', norm(s4_log(s4_exp(xi)) - xi), 1e-10) && ok;
% 2. Eq. (11): closed form of the paper == matrix-exponential form used here
x = randn(6,1); q = 1.3;
ok = check('Y (Eq. 11) paper form vs expm form', norm(s4_Y_paper(x, q) - s4_Y(x, q)), 1e-9) && ok;
% 3. identification Jacobian vs finite differences
XI = nom.XI + 0.05*randn(6,4); XI(1:3,2) = 0; M = s4_exp(0.2*randn(6,1))*nom.M; q = randn(1,4);
J = s4_jacobian(XI, M, q); g0 = s4_fk(XI, M, q); h = 1e-6; Jn = zeros(6, 30);
for k = 1:30
    X2 = XI; M2 = M;
    if k <= 24, X2(k) = X2(k) + h; else, dd = zeros(6,1); dd(k-24) = h; M2 = s4_exp(dd)*M; end
    Jn(:,k) = s4_log(s4_fk(X2, M2, q)/g0)/h;
end
ok = check('Jacobian vs finite differences', max(abs(J(:) - Jn(:))), 1e-4) && ok;
% 4. SVD pose estimate recovers a known pose
T = s4_exp([0.4*randn(3,1); 0.1*randn(3,1)]); P0 = S.R.P0;
ok = check('SVD pose (Arun)', norm(s4_arun(P0, s4_points(T, P0)) - T), 1e-10) && ok;
% 5. nominal home pose = CAD numbers
g = s4_fk(nom.XI, nom.M, zeros(1,4));
ok = check('home tool xy = J3 axis (CAD)', norm(g(1:2,4) - S.R.pJ3(1:2)), 1e-12) && ok;
% 6. IK round trip (nominal + analytic)
qT = [0.3 -0.02 0.5 -0.4]; gT = s4_fk(nom.XI, nom.M, qT);
qI = s4_ik_nominal(S.R, gT(1:3,4), atan2(gT(2,1), gT(1,1)));
ok = check('analytic IK round trip', norm(s4_wrap(qI - qT)), 1e-9) && ok;
% 7. GMR reproduces a linear relation exactly
X = [randn(200,1), randn(200,1)]; X(:,1) = 2*X(:,2) + 0.5;
G = s4_gmm_fit(X, 1, struct('reg',1e-9,'restarts',1,'maxIter',50,'tol',1e-9));
ok = check('GMR linear regression', abs(s4_gmr(G, 0.7, 2, 1) - 1.9), 1e-4) && ok;
% 8. small identification problem recovers an exact model (no noise)
S.E.sagFullReach = 0; S.E.tiltFullReachDeg = 0; S.E.eccAmp(:) = 0; S.E.ecc2Amp = 0;
S.E.screwWobble = 0; S.C.measNoise = 0; S.E.backlash(:) = 0;
A = s4_actual_robot(S); Q = s4_sample_poses(S.R, 25); Pm = s4_measure(A, Q, S);
mP = s4_identify(Q, Pm, S.R.P0, nom, S.R.types, 'position', S.C);
Qv = s4_sample_poses(S.R, 20); e = 0;
for j = 1:20
    e = max(e, norm(s4_points(A.fk(Qv(j,:)), S.R.P0test) - s4_points(s4_model_fk(mP, Qv(j,:)), S.R.P0test)));
end
ok = check('POE-P recovers exact geometric errors [m]', e, 1e-7) && ok;
if ok, fprintf('ALL TESTS PASSED\n\n'); else, warning('Some self-tests FAILED'); end
end
function ok = check(name, val, tol)
ok = val < tol;
st = 'PASS'; if ~ok, st = 'FAIL'; end
fprintf('  [%s] %-45s %.2e (tol %.0e)\n', st, name, val, tol);
end
