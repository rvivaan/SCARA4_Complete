function dd = joint_depth(jb)
%JOINT_DEPTH  Count joints from World Frame (or base body) to each joint block in jb.
par = get_param(jb{1}, 'Parent');
if ~all(strcmp(cellfun(@(b) get_param(b,'Parent'), jb, 'UniformOutput', false), par))
    error('joints are in different subsystems');
end
blk = find_system(par, 'SearchDepth', 1, 'LookUnderMasks', 'all', 'Type', 'Block');
blk = blk(~strcmp(blk, par));
h = cell2mat(get_param(blk, 'Handle')); n = numel(h); A = false(n);
for i = 1:n
    for j = nbh(h(i))'
        k = find(h == j, 1);
        if ~isempty(k), A(i,k) = true; A(k,i) = true; end
    end
end
jh = cell2mat(get_param(jb, 'Handle')); isJ = ismember(h, jh);
ref = cell(n,1);
for i = 1:n, try, ref{i} = get_param(h(i), 'ReferenceBlock'); catch, ref{i} = ''; end, end
s0 = find(~cellfun(@isempty, regexp(ref, 'World Frame$', 'once')));
if isempty(s0), s0 = find(~cellfun(@isempty, regexpi(blk, '/base[^/]*$', 'once'))); end
if isempty(s0), error('no World Frame or base body found'); end
dist = inf(n,1); dist(s0) = isJ(s0); done = false(n,1);
for it = 1:n
    cc = dist; cc(done) = inf; [m, u] = min(cc);
    if isinf(m), break; end
    done(u) = true;
    for v = find(A(u,:))
        nd = dist(u) + isJ(v);
        if nd < dist(v), dist(v) = nd; end
    end
end
dd = arrayfun(@(x) dist(h == x), jh);
end
