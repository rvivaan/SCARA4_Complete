%% check_jacobian4.m  -  verifies the maths for the RPRR chain before trusting results
here = fileparts(mfilename('fullpath'));  if isempty(here), here = pwd; end
addpath(here, fullfile(here,'lib'));  C = config_cal4();
[Xi, xst] = scara4_nominal(C);  q = [0.4; -60; -0.7; 1.2];  h = 1e-6;
x = [0.1;0.2;0.97;5;-3;2];  O = ad_small(x);  E = expm([O*0.7, eye(6); zeros(6), zeros(6)]);
fprintf('1) Eq.11 closed form vs series       : %.1e\n', max(max(abs(A_matrix(x,0.7) - 0.7*E(1:6,7:12)))));
J = poe_jacobian(Xi, xst, q);  g0 = poe_fk(Xi, xst, q);  x0 = [Xi(:); xst];  Jn = zeros(size(J));
for c = 1:numel(x0)
    xx = x0;  xx(c) = xx(c) + h;
    Jn(:,c) = log_se3(poe_fk(reshape(xx(1:24),6,4), xx(25:30), q)/g0)/h;
end
fprintf('2) POE Jacobian vs finite difference : %.1e (relative)\n', max(abs(J(:)-Jn(:)))/max(abs(J(:))));
Tt = exp_twist([0.1;-0.2;0.3;10;20;-5]);  P = (Tt(1:3,1:3)*C.P0.' + Tt(1:3,4)).';
fprintf('3) Arun SVD pose recovery            : %.1e\n', max(max(abs(arun_svd(C.P0,P) - Tt))));
fprintf('   (1 and 3 should be < 1e-10, 2 < 1e-5)\n');
