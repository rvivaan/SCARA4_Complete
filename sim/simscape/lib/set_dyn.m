function set_dyn(blk, patterns, value)
%SET_DYN  Set a Simscape joint dialog parameter found by regex pattern.
dp = get_param(blk, 'DialogParameters'); names = fieldnames(dp);
for k = 1:numel(patterns)
    hit = names(~cellfun(@isempty, regexpi(names, patterns{k}, 'once')));
    hit = hit(~contains(hit, {'Total','Constraint'}, 'IgnoreCase', true));
    if isempty(hit), continue; end
    set_param(blk, hit{1}, value); return
end
fprintf('\nParameters on %s:\n', getfullname(blk)); fprintf('  %s\n', names{:});
error('No parameter matching "%s" - paste the list printed above.', patterns{1});
end
