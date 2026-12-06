function [models, info] = s4_calibrate(Q, Pm, S, cb)
%S4_CALIBRATE  Complete three-stage algorithm of the paper (Fig. 1).
%   Stage 1: kinematic + augmented model (s4_nominal_model / s4_model_fk)
%   Stage 2: POE parameter identification (position only -> POE-P; full pose -> POE)
%   Stage 3: residuals (SVD pose) + GMM training (EM) -> POE-P-GMM and POE-GMM
%   Returns models = {Nominal, POE, POE-P, POE-GMM, POE-P-GMM}.
%   cb (optional) : struct of callbacks used by the visual demo.
if nargin < 4, cb = struct(); end
R = S.R; C = S.C; P0 = R.P0;
nom = s4_nominal_model(R);
[mP, iP] = s4_identify(Q, Pm, P0, nom, R.types, 'position', C, field(cb, 'iterPos'));
mP.name = 'POE-P';
[mF, iF] = s4_identify(Q, Pm, P0, nom, R.types, 'pose', C, field(cb, 'iterPose'));
mF.name = 'POE';
fn = field(cb, 'stage3'); if ~isempty(fn), fn('start'); end
EP = s4_residuals(Q, Pm, P0, mP);
EF = s4_residuals(Q, Pm, P0, mF);
gP = s4_gmm_train(Q, Pm, P0, mP, EP, C);
gF = s4_gmm_train(Q, Pm, P0, mF, EF, C);
mPG = mP; mPG.gmm = gP; mPG.name = 'POE-P-GMM';
mFG = mF; mFG.gmm = gF; mFG.name = 'POE-GMM';
models = {nom, mF, mP, mFG, mPG};
info = struct('pos', iP, 'pose', iF, 'resP', EP, 'resF', EF);
end
function f = field(s, name)
if isfield(s, name), f = s.(name); else, f = []; end
end
