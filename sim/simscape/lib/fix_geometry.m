function fix_geometry(mdl, roots, usePlaceholder)
%FIX_GEOMETRY  Resolve part geometry file references in a Simscape Multibody model.
%   Searches roots for STEP/STL files and updates each FileName parameter to an
%   absolute path so the saved .slx works from any working directory. Missing files
%   receive a placeholder cube STL when usePlaceholder is true.
blks = find_system(mdl, 'LookUnderMasks','all', 'FollowLinks','on', 'Type','Block');
ref = struct('blk',{},'prm',{},'file',{},'quoted',{});
for k = 1:numel(blks)
    try, dp = get_param(blks{k}, 'DialogParameters'); catch, continue; end
    if isempty(dp), continue; end
    n = fieldnames(dp); n = n(~cellfun(@isempty, regexpi(n, 'File(Name)?$', 'once')));
    for j = 1:numel(n)
        v = get_param(blks{k}, n{j}); if ~ischar(v), continue; end
        f = strtrim(v); qq = numel(f) > 1 && f(1) == '''' && f(end) == '''';
        if qq, f = f(2:end-1); end
        if isempty(regexpi(f, '\.(step|stp|stl|igs|iges|sldprt)$', 'once')), continue; end
        ref(end+1) = struct('blk',blks{k},'prm',n{j},'file',f,'quoted',qq); %#ok<AGROW>
    end
end
if isempty(ref), return; end

idx = containers.Map();
for r = 1:numel(roots)
    if ~isfolder(roots{r}), continue; end
    for e = {'*.step','*.stp','*.STEP','*.STP','*.stl','*.STL'}
        dd = dir(fullfile(roots{r}, '**', e{1}));
        for i = 1:numel(dd)
            key = lower(dd(i).name);
            if ~isKey(idx, key), idx(key) = fullfile(dd(i).folder, dd(i).name); end
        end
    end
end

left = 0; ph = '';
for i = 1:numel(ref)                  % store full paths so the saved model works anywhere
    [~, nm, ex] = fileparts(ref(i).file); key = lower([nm ex]);
    if isKey(idx, key)
        setfile(ref(i), idx(key));
    elseif ~isfile(ref(i).file) && isempty(which(ref(i).file))
        left = left + 1;
        if usePlaceholder
            if isempty(ph), ph = fullfile(pwd, 'scara4_placeholder.stl'); write_cube_stl(ph, 0.01); end
            setfile(ref(i), ph);
        end
    end
end
if left > 0 && ~usePlaceholder
    error('Copy the STEP files into cad/simscape_export/ or set PLACEHOLDER_GEOMETRY = true.');
end
fprintf('Geometry files: %d referenced, %d missing', numel(ref), left);
if left > 0, fprintf(' (placeholder cubes used; dynamics unaffected).\n');
else,        fprintf(' (all resolved).\n'); end
end
