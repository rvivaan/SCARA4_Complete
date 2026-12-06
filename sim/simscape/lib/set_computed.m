function set_computed(blk, kind)
%SET_COMPUTED  Set joint force/torque actuation to automatically computed (pattern lookup).
dp = get_param(blk, 'DialogParameters'); names = fieldnames(dp);
for k = 1:numel(names)
    nm = names{k};
    if ~isfield(dp.(nm), 'Enum') || isempty(regexpi(nm, 'Actuat', 'once')) ...
            || ~isempty(regexpi(nm, 'Motion', 'once')), continue; end
    en = dp.(nm).Enum;
    i = find(~cellfun(@isempty, regexpi(en, 'Comput', 'once')), 1);
    if isempty(i), continue; end
    set_param(blk, nm, en{i}); return
end
error('No "computed %s" option found on %s.', lower(kind), getfullname(blk));
end
