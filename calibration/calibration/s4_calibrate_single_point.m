function [models, info, err] = s4_calibrate_single_point(varargin)
%S4_CALIBRATE_SINGLE_POINT  3-stage POE-P-GMM calibration from ONE measured point per pose.
%   Usage 1:
%     [models, info, err] = s4_calibrate_single_point(csvFile)
%     [models, info, err] = s4_calibrate_single_point(csvFile, P0, S)
%   Usage 2:
%     [models, info, err] = s4_calibrate_single_point(Q_train, P_train, Q_test, P_test, P0, S)
%
%   Stage 2 runs s4_identify in 'position' mode with 3x1 tip P0 (truncated SVD
%   handles the rank loss without identifying tool orientation).
%   Stage 3 fits a GMM on 3x1 tip residuals [e; q] and GMR adds a translation
%   correction to the tip position.
%
%   Returns models = {Nominal, POE-P, POE-P-GMM}, info (including firmware-
%   exportable 6D-twist equivalent info.exportModel), and err [mm] (mTest x 3).

if ischar(varargin{1}) || isstring(varargin{1})
    csvFile = char(varargin{1});
    if nargin >= 2 && ~isempty(varargin{2}), P0 = varargin{2}; else, P0 = [0; 0; 0]; end
    if nargin >= 3 && ~isempty(varargin{3}), S  = varargin{3}; else, S  = s4_params(); end
    D = s4_load_single_point_csv(csvFile);
    if ~any(D.trainIdx)
        D.trainIdx = true(size(D.Q, 1), 1);
    end
    Qtr = D.Q(D.trainIdx, :);  Ptr = D.P(:, D.trainIdx);
    Qte = D.Q(D.testIdx,  :);  Pte = D.P(:, D.testIdx);
else
    Qtr = varargin{1};  Ptr = varargin{2};
    if nargin >= 3, Qte = varargin{3}; else, Qte = zeros(0, 4); end
    if nargin >= 4, Pte = varargin{4}; else, Pte = zeros(3, 0); end
    if nargin >= 5 && ~isempty(varargin{5}), P0 = varargin{5}; else, P0 = [0; 0; 0]; end
    if nargin >= 6 && ~isempty(varargin{6}), S  = varargin{6}; else, S  = s4_params(); end
end

P0 = P0(:);
if numel(P0) ~= 3
    error('s4:singlePointP0', 'P0 must be 3x1 for single-point calibration.');
end

nom = s4_nominal_model(S.R);
Pm = reshape(Ptr, 3, 1, []);
[mP, iP] = s4_identify(Qtr, Pm, P0, nom, S.R.types, 'position', S.C);
mP.name = 'POE-P';

[gP, EP] = s4_gmm_train_single_point(Qtr, Ptr, P0, mP, S.C);
mPG = mP; mPG.gmm = gP; mPG.name = 'POE-P-GMM';

models = {nom, mP, mPG};
info = struct('pos', iP, 'resP', EP, 'P0', P0, 'exportModel', to_export_model(mPG));

err = zeros(size(Qte, 1), numel(models));
if ~isempty(Qte)
    for j = 1:size(Qte, 1)
        for k = 1:numel(models)
            pp = s4_predict_single_point(models{k}, Qte(j,:), P0);
            err(j, k) = norm(Pte(:,j) - pp) * 1e3;
        end
    end
    fprintf('\nSingle-point mean test error [mm] (%d test poses): Nominal %.3f | POE-P %.3f | POE-P-GMM %.3f\n', ...
        size(Qte, 1), mean(err(:,1)), mean(err(:,2)), mean(err(:,3)));
end
end

function expMdl = to_export_model(mPG)
% Embed 3D translation GMM into a 6D zero-rotation twist GMM so s4_model_fk
% and s4_export_firmware work without altering the existing 6D pipeline.
gm3 = mPG.gmm;
G3 = gm3.G;
K = G3.K;
mu6 = zeros(10, K);
mu6(4:10, :) = G3.mu;
Sig6 = zeros(10, 10, K);
for k = 1:K
    Sig6(1:3, 1:3, k) = 1e-9 * eye(3);
    Sig6(4:10, 4:10, k) = G3.Sigma(:, :, k);
end
G6 = struct('K', K, 'alpha', G3.alpha, 'mu', mu6, 'Sigma', Sig6, 'll', G3.ll, 'iter', G3.iter);
gm6 = struct('G', G6, 'muX', [0 0 0 gm3.muX], 'sdX', [1 1 1 gm3.sdX], ...
    'K', gm3.K, 'Ks', gm3.Ks, 'cvErr', gm3.cvErr, 'cvErr0', gm3.cvErr0);
expMdl = mPG;
expMdl.gmm = gm6;
end
