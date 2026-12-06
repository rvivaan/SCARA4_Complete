function J = auto_map(jb, isRev, isPri)
%AUTO_MAP  Identify J1/Z/J2/J3 Simscape joint blocks from kinematic chain depth or body names.
J = {};
try
    dd = joint_depth(jb);
    rv = find(isRev); [dr, o] = sort(dd(rv)); rv = rv(o); pz = find(isPri, 1);
    if all(isfinite(dd)) && numel(unique(dr)) == 3
        J = {jb{rv(1)}, jb{pz}, jb{rv(2)}, jb{rv(3)}};
        fprintf('\nJoint order from the kinematic chain (depths %s, Z %d).\n', mat2str(dr(:)'), dd(pz));
    end
catch err
    fprintf('\nChain search failed (%s).\n', err.message);
end
if isempty(J), J = map_by_names(jb, isRev, isPri); end
tg = {'J1','Z','J2','J3'};
for a = 1:4
    fprintf('  %-2s = %-12s connects: %s\n', tg{a}, getn(J{a}), strjoin(nb_names(J{a}), ' <-> '));
end
end
