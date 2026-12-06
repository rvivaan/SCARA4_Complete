function [mdl, info] = s4_identify(Q, Pm, P0, mdl0, types, mode, C, iterFcn)
%S4_IDENTIFY  Stage 2: iterative least-squares identification of all POE parameters.
%   mode = 'position' : POE-P, position data only, paper Eq. (28)-(35)
%   mode = 'pose'     : POE, full pose from the SVD estimate (the paper's POE baseline)
%   Q  : m x n joint values;  Pm : 3 x s x m measured points;  P0 : 3 x s tool points
%   iterFcn(it, rms, mdl) is called every iteration (used by the visual demo).
if nargin < 8, iterFcn = []; end
m = size(Q, 1); s = size(P0, 2); n = size(Q, 2); nPar = 6*n + 6;
mdl = mdl0; info.rms = []; info.rank = NaN;
usePos = strcmp(mode, 'position');
if ~usePos
    Om = zeros(4, 4, m);
    for j = 1:m, Om(:,:,j) = s4_arun(P0, Pm(:,:,j)); end
end
for it = 1:C.maxIter
    if usePos, A = zeros(3*s*m, nPar); b = zeros(3*s*m, 1);
    else,      A = zeros(6*m, nPar);   b = zeros(6*m, 1);   end
    r = 0;
    for j = 1:m
        g = s4_fk(mdl.XI, mdl.M, Q(j,:));
        Jg = s4_jacobian(mdl.XI, mdl.M, Q(j,:));
        if usePos
            for k = 1:s
                Pn = g(1:3,1:3)*P0(:,k) + g(1:3,4);
                A(r+(1:3), :) = [-s4_skew(Pn), eye(3)]*Jg;      % Eq. (31)
                b(r+(1:3))    = Pm(:,k,j) - Pn;                 % Eq. (30)
                r = r + 3;
            end
        else
            A(r+(1:6), :) = Jg;
            b(r+(1:6))    = s4_log(Om(:,:,j)/g);                % Eq. (8)
            r = r + 6;
        end
    end
    % Eq. (35) solved with a truncated SVD: the generic POE parameter set has
    % redundant directions, so (J'J)^-1 would be singular.
    [U, Sv, V] = svd(A, 'econ'); sv = diag(Sv);
    keep = sv > sv(1)*C.svdTol;
    x = V(:,keep)*((U(:,keep)'*b)./sv(keep));
    info.rms(end+1) = sqrt(mean(b.^2)); info.rank = nnz(keep);
    if ~isempty(iterFcn), iterFcn(it, info.rms(end), mdl); end
    for i = 1:n, mdl.XI(:,i) = mdl.XI(:,i) + x(6*i-5:6*i); end    % Q <- Q + x
    mdl.XI = s4_project_twists(mdl.XI, types);
    mdl.M  = s4_exp(x(6*n+1:6*n+6))*mdl.M;
    if norm(x) < C.tolStep, break; end
end
info.iterations = it;
end
