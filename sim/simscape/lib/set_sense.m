function set_sense(blk, kind)
%SET_SENSE  Enable torque/force sensing on a Simscape joint (pattern lookup).
dp = get_param(blk, 'DialogParameters'); names = fieldnames(dp);
isB = false(size(names));
for k = 1:numel(names)
    v = get_param(blk, names{k}); isB(k) = ischar(v) && any(strcmpi(v, {'on','off'}));
end
c = names(isB & ~cellfun(@isempty, regexpi(names, kind, 'once')));
c = c(cellfun(@isempty, regexpi(c, 'Mode|Total|Constraint|Limit|Spring|Damp|Internal|Friction|Bound', 'once')));
if isempty(c), error('No %s-sensing parameter found on %s.', kind, getfullname(blk)); end
sc = ~cellfun(@isempty, regexpi(c, 'Actuat', 'once'))*2 + ~cellfun(@isempty, regexpi(c, 'Sens', 'once'));
[~, i] = max(sc); set_param(blk, c{i}, 'on');
end
