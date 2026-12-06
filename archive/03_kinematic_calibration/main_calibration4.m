%% main_calibration4.m
% Kinematic calibration of the 4-DOF SCARA (J1 rev - Z prism - J2 rev - J3 rev) following
%   X. Luo, Y. Xian et al., "Robotic Kinematic Calibration with Only Position Data and
%   Consideration of Non-geometric Errors Using POE-Based Model and Gaussian Mixture
%   Models", IEEE/RSJ IROS 2023.
% STAGE 1  nominal POE model from the CAD + augmented model (Eq. 17)
% STAGE 2  identification from marker positions only (Eqs. 25-35)
% STAGE 3  residual poses by SVD (Eqs. 37-42) -> GMM (EM) -> GMR (Eqs. 18-24)
% Compared (paper Table I): Nominal | POE | POE-P | POE-GMM | POE-P-GMM, plus a tool-frame variant.

clear; clc; close all;
here = fileparts(mfilename('fullpath'));  if isempty(here), here = pwd; end
addpath(here, fullfile(here,'lib'));
C = config_cal4();  rs = RandStream('mt19937ar','Seed',C.seed);

%% STAGE 1
[Xi_n, xst_n, jtype] = scara4_nominal(C);
R = make_actual_robot4(Xi_n, xst_n, jtype, C);
fprintf('Nominal model: %d joints (%s), L1 = %.1f mm, L2 = %.1f mm\n', size(Xi_n,2), ...
    strjoin(jtype,''), norm(C.J2 - C.J1), norm(C.J3 - C.J2));

%% Data
DS = cell(1, 1 + numel(C.n_test));
DS{1} = generate_dataset4(R, C.n_train, C, rs);
for t = 1:numel(C.n_test), DS{1+t} = generate_dataset4(R, C.n_test(t), C, rs); end
tr = DS{1};
dsn = [{'1 (train)'}, arrayfun(@(t) sprintf('%d (test)', t+1), 1:numel(C.n_test), 'UniformOutput', false)];

%% STAGE 2
[XiP, xstP, infoP] = calibrate_poe_position(Xi_n, xst_n, tr.Q, tr.Pm, C.P0, C);
fprintf('STAGE 2 POE-P: %d iterations, numerical rank %d of %d, RMS %.4f -> %.4f mm\n', ...
    infoP.iters, infoP.rank, 30, infoP.rms(1), infoP.rms(end));
[XiF, xstF, infoF] = calibrate_poe_fullpose(Xi_n, xst_n, tr.Q, tr.Theta, C);

%% STAGE 3
G_Fb = gmm_train(residual_twists(XiF, xstF, tr.Q, tr.Theta, 'base'), tr.Q, C.K, C.gmm_reg, C.gmm_iter, C.seed);
G_Pb = gmm_train(residual_twists(XiP, xstP, tr.Q, tr.Theta, 'base'), tr.Q, C.K, C.gmm_reg, C.gmm_iter, C.seed);
G_Pt = gmm_train(residual_twists(XiP, xstP, tr.Q, tr.Theta, 'tool'), tr.Q, C.K, C.gmm_reg, C.gmm_iter, C.seed);
fprintf('STAGE 3: GMM with K = %d components on [xi_g (6); q (4)]\n', C.K);

%% Evaluate
mk = @(n,X,x,G,f) struct('name',n,'Xi',X,'xst',x,'G',G,'frame',f);
models = { mk('Nominal (CAD)',             Xi_n, xst_n, [],   'base')
           mk('POE (full pose)',           XiF,  xstF,  [],   'base')
           mk('POE-P',                     XiP,  xstP,  [],   'base')
           mk('POE-GMM',                   XiF,  xstF,  G_Fb, 'base')
           mk('POE-P-GMM (paper, Eq.17)',  XiP,  xstP,  G_Pb, 'base')
           mk('POE-P-GMM (tool frame)',    XiP,  xstP,  G_Pt, 'tool') };
nm = numel(models);  nd = numel(DS);  err = cell(nm,nd);  mE = zeros(nm,nd);
for a = 1:nm
    for d = 1:nd, err{a,d} = test_point_errors(models{a}, DS{d}, C);  mE(a,d) = mean(err{a,d}); end
end

fprintf('\nMean nozzle-tip position error [mm] (cf. paper Table I)\n%-27s', 'Method');
fprintf('%11s', dsn{:});  fprintf('%11s\n', 'test mean');
for a = 1:nm
    fprintf('%-27s', models{a}.name);  fprintf('%11.3f', mE(a,:));  fprintf('%11.3f\n', mean(mE(a,2:end)));
end
ref = mean(mE(3,2:end));
for a = [1 2 4 5 6]
    fprintf('%-27s vs POE-P on test sets: %+5.0f %%\n', models{a}.name, 100*(mean(mE(a,2:end))/ref - 1));
end

%% Figures
cols = lines(nm);
figure('Name','Error per configuration (cf. paper Fig. 2)','Color','w');
for p = 1:2
    d = [1 nd];  d = d(p);  subplot(2,1,p); hold on; grid on;
    for a = 2:nm, plot(err{a,d}, '-', 'Color', cols(a,:)); end
    title(['Dataset ' dsn{d}]); xlabel('Configuration'); ylabel('Error [mm]');
    legend(cellfun(@(s) s.name, models(2:end), 'UniformOutput', false), 'Location', 'northeastoutside');
end
figure('Name','Mean errors','Color','w'); bar(mE.'); grid on; set(gca,'XTickLabel',dsn,'YScale','log');
ylim([0.05 10]); ylabel('Mean error [mm]');
legend(cellfun(@(s) s.name, models, 'UniformOutput', false), 'Location','northeastoutside');
figure('Name','Stage 2 convergence','Color','w'); semilogy(infoP.rms,'o-'); hold on; semilogy(infoF.rms,'s-');
grid on; xlabel('Iteration'); ylabel('RMS residual'); legend('POE-P [mm]','POE full pose (weighted)');
figure('Name','Error map','Color','w');  dt = DS{end};  show = [1 3 6];
for p = 1:3
    subplot(1,3,p); scatter(dt.Pt_true(:,1), dt.Pt_true(:,2), 30, err{show(p),end}, 'filled');
    axis equal; grid on; colorbar; title(models{show(p)}.name,'FontSize',9); xlabel('x [mm]'); ylabel('y [mm]');
end

calib = struct('Xi',XiP,'xst',xstP,'G',G_Pt,'frame','tool','P0',C.P0,'Pt',C.Pt);
save(fullfile(here,'calibrated_model4.mat'), 'calib', 'C', 'mE');
fprintf('\nSaved calibrated_model4.mat  (corrected FK: predict_pose(calib, q))\n');
