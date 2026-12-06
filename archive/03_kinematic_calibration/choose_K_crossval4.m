%% choose_K_crossval4.m  -  pick K by 5-fold cross-validation on the training set
% Run after main_calibration4 (uses tr, XiP, xstP, C). Also scores POE-P alone ("no GMM")
% on the same folds, so you can see whether any GMM helps at all.
frame = 'tool';  nf = 5;  m = size(tr.Q,1);
idx = mod(randperm(RandStream('mt19937ar','Seed',C.seed+1), m), nf) + 1;
cv = nan(numel(C.K_sweep),1);  e0 = [];
for a = 1:numel(C.K_sweep)
    K = C.K_sweep(a);  e = [];
    for f = 1:nf
        trn = idx ~= f;  val = idx == f;
        Gf = gmm_train(residual_twists(XiP, xstP, tr.Q(trn,:), tr.Theta(trn), frame), tr.Q(trn,:), K, C.gmm_reg, C.gmm_iter, C.seed);
        sub.Q = tr.Q(val,:);  Th = tr.Theta(val);  sub.Pt_true = zeros(nnz(val),3);
        for k = 1:nnz(val), p = Th{k}*[C.Pt(:);1]; sub.Pt_true(k,:) = p(1:3).'; end
        e = [e; test_point_errors(struct('Xi',XiP,'xst',xstP,'G',Gf,'frame',frame), sub, C)]; %#ok<AGROW>
        if a == 1
            e0 = [e0; test_point_errors(struct('Xi',XiP,'xst',xstP,'G',[],'frame',frame), sub, C)]; %#ok<AGROW>
        end
    end
    cv(a) = mean(e);  fprintf('K = %d : CV error %.4f mm\n', K, cv(a));
end
fprintf('No GMM (POE-P only) : CV error %.4f mm\n', mean(e0));
[~, b] = min(cv);  fprintf('Best K = %d -> set C.K in config_cal4.m (keep the GMM only if it beats "No GMM")\n', C.K_sweep(b));
