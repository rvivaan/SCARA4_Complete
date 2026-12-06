function J = map_by_names(jb, isRev, isPri)
%MAP_BY_NAMES  Fallback joint mapping using connected body names.
fprintf('\nMapping joints by the names of the bodies they connect.\n');
rv = find(isRev); sc = zeros(numel(rv),1);
for k = 1:numel(rv)
    tx = lower(strjoin(nb_names(jb{rv(k)}), ' '));
    if contains(tx,'tool') || contains(tx,'gripper'), sc(k) = 3;
    elseif contains(tx,'link2') || contains(tx,'arm_2'), sc(k) = 2;
    elseif contains(tx,'base') || contains(tx,'column'), sc(k) = 1; end
end
if ~isequal(sort(sc(:))', [1 2 3])
    error('Could not identify joints automatically - run MODE=''identify'' and set JOINT_MAP.');
end
J = {jb{rv(sc==1)}, jb{find(isPri,1)}, jb{rv(sc==2)}, jb{rv(sc==3)}};
end
