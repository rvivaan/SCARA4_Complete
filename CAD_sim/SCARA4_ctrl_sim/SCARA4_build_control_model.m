function MDL = SCARA4_build_control_model(xmlFile)
%SCARA4_BUILD_CONTROL_MODEL  Builds SCARA4_ctrl.slx: the SolidWorks Simscape
%   Multibody model with the four arm joints driven by the stepper/controller
%   block (SCARA4StepperPlant). Forward dynamics: torque in, motion computed.
%
%   SCARA4_build_control_model            finds the .xml automatically
%   SCARA4_build_control_model(xmlFile)   uses the given XML export
%
%   The model is saved next to the XML (with smimport's DataFile).

MDL = 'SCARA4_ctrl';
TAG = {'J1','Z','J2','J3'};
here = fileparts(mfilename('fullpath'));  addpath(here);
if nargin < 1 || isempty(xmlFile), xmlFile = find_xml(here); end
[xmlDir, nm, ex] = fileparts(xmlFile);
if isempty(xmlDir), xmlDir = pwd; end
xmlFile = fullfile(xmlDir, [nm ex]);
addpath(xmlDir);
fprintf('Building %s from %s\n', MDL, xmlFile);

% Default configuration (the block evaluates SCARA4_CFG from the base workspace)
P = scara4_mb_params();
cfg = struct('P', P, 'traj', scara4_make_traj(P, zeros(2,4), 1), 'closed', true, ...
    'dist', struct('on', false, 'axis', 1, 'mag', 0, 't0', 0, 'dur', 0));
assignin('base', 'SCARA4_CFG', cfg);

if bdIsLoaded(MDL), close_system(MDL, 0); end
slx = fullfile(xmlDir, [MDL '.slx']);
if isfile(slx), delete(slx); end
old = cd(xmlDir);  cleanupObj = onCleanup(@() cd(old));

%% Import
try
    smimport(xmlFile, 'ModelName', MDL);
catch
    h = smimport(xmlFile);  save_system(h, slx);
end
load_system(MDL);
mc = find_system(MDL, 'LookUnderMasks','all', 'FollowLinks','on', ...
    'RegExp','on', 'ReferenceBlock','Mechanism Configuration$');
try, set_param(mc{1}, 'GravityVector', '[0 0 -9.80665]');
catch, warning('Set gravity [0 0 -9.80665] manually in the Mechanism Configuration block.'); end

%% Joints
jb = find_system(MDL, 'LookUnderMasks','all', 'FollowLinks','on', ...
    'RegExp','on', 'ReferenceBlock','Joints/(Revolute|Prismatic|Cylindrical) Joint$');
jtype = cellfun(@(b) regexp(get_param(b,'ReferenceBlock'), ...
    '(Revolute|Prismatic|Cylindrical)', 'match', 'once'), jb, 'UniformOutput', false);
if any(strcmp(jtype,'Cylindrical')), error('Z imported as Cylindrical - lock its rotation in SolidWorks.'); end
isRev = strcmp(jtype,'Revolute');  isPri = strcmp(jtype,'Prismatic');
if nnz(isRev) ~= 3 || nnz(isPri) ~= 1
    error('Expected 3 revolute + 1 prismatic joint, found %d + %d.', nnz(isRev), nnz(isPri));
end
J = auto_map(jb, isRev, isPri);
par = get_param(J{1}, 'Parent');

%% Controller / drive block and signal routing
pos = cell2mat(get_param(find_system(par,'SearchDepth',1,'Type','Block'), 'Position'));
x0 = max(pos(:,3)) + 250;  y0 = min(pos(:,2));
sb = add_block('simulink/User-Defined Functions/MATLAB System', ...
    [par '/MAX32690_TMC2209_Drives'], 'MakeNameUnique','on', 'Position', [x0 y0 x0+180 y0+120]);
set_param(sb, 'System', 'SCARA4StepperPlant');
try, set_param(sb, 'SimulateUsing', 'Interpreted execution');
catch, warning('Set "Simulate using" = Interpreted execution on the MATLAB System block.'); end
set_param(sb, 'Cfg', 'SCARA4_CFG');

qm = add_block('simulink/Signal Routing/Mux', [par '/q_mux'],  'MakeNameUnique','on', ...
    'Inputs','4', 'Position', [x0-80 y0 x0-75 y0+60]);
wm = add_block('simulink/Signal Routing/Mux', [par '/qd_mux'], 'MakeNameUnique','on', ...
    'Inputs','4', 'Position', [x0-80 y0+70 x0-75 y0+130]);
dm = add_block('simulink/Signal Routing/Demux', [par '/tau_demux'], 'MakeNameUnique','on', ...
    'Outputs','4', 'Position', [x0+240 y0 x0+245 y0+80]);
tw = add_block('simulink/Sinks/To Workspace', [par '/ctrl_log'], 'MakeNameUnique','on', ...
    'VariableName','ctrl_log', 'SaveFormat','Timeseries', ...
    'Decimation', num2str(round(1/P.F_CTRL/P.DT_BLOCK)), 'Position', [x0+240 y0+100 x0+320 y0+130]);
hs = get_param(sb,'PortHandles');  hq = get_param(qm,'PortHandles');
hw = get_param(wm,'PortHandles');  hd = get_param(dm,'PortHandles');  ht = get_param(tw,'PortHandles');
add_line(par, hq.Outport(1), hs.Inport(1), 'autorouting','on');
add_line(par, hw.Outport(1), hs.Inport(2), 'autorouting','on');
add_line(par, hs.Outport(1), hd.Inport(1), 'autorouting','on');
add_line(par, hs.Outport(2), ht.Inport(1), 'autorouting','on');

%% Rig each joint: torque/force by input, motion computed, sense q and qd
for a = 1:4
    isPr = (a == 2);
    [tp, qp, wp] = rig_fd(J{a}, isPr);
    if isPr, uT = 'N'; uQ = 'm'; uW = 'm/s'; else, uT = 'N*m'; uQ = 'rad'; uW = 'rad/s'; end
    p = get_param(J{a}, 'Position');
    s2 = add_block('nesl_utility/Simulink-PS Converter', [par '/tau_' TAG{a}], 'MakeNameUnique','on', ...
        'Position', [p(1)-120 p(2)-70 p(1)-90 p(2)-50]);
    set_param(s2, 'Unit', uT);
    c1 = add_block('nesl_utility/PS-Simulink Converter', [par '/q_' TAG{a}], 'MakeNameUnique','on', ...
        'Position', [p(3)+90 p(4)+40 p(3)+120 p(4)+60]);
    set_param(c1, 'Unit', uQ);
    c2 = add_block('nesl_utility/PS-Simulink Converter', [par '/qd_' TAG{a}], 'MakeNameUnique','on', ...
        'Position', [p(3)+90 p(4)+80 p(3)+120 p(4)+100]);
    set_param(c2, 'Unit', uW);
    h2 = get_param(s2,'PortHandles');  h3 = get_param(c1,'PortHandles');  h4 = get_param(c2,'PortHandles');
    add_line(par, hd.Outport(a), h2.Inport(1), 'autorouting','on');
    add_line(par, h2.RConn(1), tp, 'autorouting','on');
    add_line(par, qp, h3.LConn(1), 'autorouting','on');
    add_line(par, h3.Outport(1), hq.Inport(a), 'autorouting','on');
    add_line(par, wp, h4.LConn(1), 'autorouting','on');
    add_line(par, h4.Outport(1), hw.Inport(a), 'autorouting','on');
end

%% Geometry, solver, save
fix_geometry(MDL, {xmlDir, here, fileparts(xmlDir)}, true);
set_param(MDL, 'StopTime', '2', 'MaxStep', '5e-4', 'ReturnWorkspaceOutputs', 'on');
try, set_param(MDL, 'SimMechanicsOpenEditorOnUpdate', 'on'); catch, end
save_system(MDL, slx);
save(fullfile(here, 'SCARA4_ctrl_location.mat'), 'xmlDir');
fprintf('Saved %s\n', slx);
end

%% ======================= LOCAL FUNCTIONS =======================
function f = find_xml(here)
up = fileparts(here);
x = [dir(fullfile(here,'*.xml')); dir(fullfile(here,'*','*.xml')); ...
     dir(fullfile(up,'*.xml'));   dir(fullfile(up,'*','*.xml'))];
if isempty(x)
    error('SCARA4:noXml', 'No .xml found near %s. Call SCARA4_build_control_model(''path\\to\\file.xml'').', here);
end
full = unique(arrayfun(@(s) fullfile(s.folder, s.name), x, 'UniformOutput', false), 'stable');
if numel(full) > 1
    fprintf('Several .xml files found:\n'); fprintf('  %s\n', full{:});
    error('SCARA4:manyXml', 'Several .xml files found. Call SCARA4_build_control_model(''path\\to\\file.xml'').');
end
f = full{1};
end

function [tp, qp, wp] = rig_fd(blk, isPrism)
h0 = conn(blk);
set_enum(blk, 'Comput', true);                    % motion: automatically computed
set_enum(blk, 'Input',  false);                   % torque/force: provided by input
h1 = conn(blk);  tp = one(setdiff(h1, h0), blk, 'actuation input');
set_sense_kind(blk, 'Position');
h2 = conn(blk);  qp = one(setdiff(h2, h1), blk, 'position output');
set_sense_kind(blk, 'Velocity');
h3 = conn(blk);  wp = one(setdiff(h3, h2), blk, 'velocity output');
k = 'torque'; if isPrism, k = 'force'; end
fprintf('  %s: %s input, q and qd sensed\n', get_param(blk,'Name'), k);
end

function h = one(h, blk, what)
if numel(h) ~= 1
    error('Could not identify the %s port on %s (found %d new ports).', what, getfullname(blk), numel(h));
end
end

function set_enum(blk, valPat, isMotion)
dp = get_param(blk, 'DialogParameters');  names = fieldnames(dp);
for k = 1:numel(names)
    nm = names{k};
    if ~isfield(dp.(nm), 'Enum') || isempty(regexpi(nm, 'Actuat', 'once')), continue; end
    if isMotion ~= ~isempty(regexpi(nm, 'Motion', 'once')), continue; end
    en = dp.(nm).Enum;
    i = find(~cellfun(@isempty, regexpi(en, valPat, 'once')), 1);
    if isempty(i), continue; end
    set_param(blk, nm, en{i});  return
end
list_params(blk);
error('No actuation option matching "%s" on %s - paste the list above.', valPat, getfullname(blk));
end

function set_sense_kind(blk, kind)
dp = get_param(blk, 'DialogParameters');  names = fieldnames(dp);
isB = false(size(names));
for k = 1:numel(names)
    v = get_param(blk, names{k});  isB(k) = ischar(v) && any(strcmpi(v, {'on','off'}));
end
c = names(isB & ~cellfun(@isempty, regexpi(names, kind, 'once')));
c = c(cellfun(@isempty, regexpi(c, ...
    'Target|Limit|Total|Constraint|Actuat|Spring|Damp|Equilibrium|Internal|Bound|Priority|Specify', 'once')));
if isempty(c)
    list_params(blk);
    error('No %s-sensing option on %s - paste the list above.', kind, getfullname(blk));
end
sc = ~cellfun(@isempty, regexpi(c, 'Sens', 'once'));
[~, i] = max(sc);  set_param(blk, c{i}, 'on');
end

function list_params(blk)
dp = get_param(blk, 'DialogParameters');  names = fieldnames(dp);
fprintf('\nParameters on %s:\n', getfullname(blk));
for k = 1:numel(names)
    ex = '';  if isfield(dp.(names{k}), 'Enum'), ex = ['  [' strjoin(dp.(names{k}).Enum, ' | ') ']']; end
    fprintf('  %-40s = %s%s\n', names{k}, num2str(get_param(blk, names{k})), ex);
end
end

function h = conn(blk)
ph = get_param(blk, 'PortHandles');  h = [ph.LConn(:); ph.RConn(:)];
end

function n = getn(b), n = get_param(b, 'Name'); end

function J = auto_map(jb, isRev, isPri)
J = {};
try
    dd = joint_depth(jb);
    rv = find(isRev); [dr, o] = sort(dd(rv)); rv = rv(o); pz = find(isPri, 1);
    if all(isfinite(dd)) && numel(unique(dr)) == 3
        J = {jb{rv(1)}, jb{pz}, jb{rv(2)}, jb{rv(3)}};
    end
catch err
    fprintf('Chain search failed (%s).\n', err.message);
end
if isempty(J), J = map_by_names(jb, isRev, isPri); end
tg = {'J1','Z','J2','J3'};
for a = 1:4
    fprintf('  %-2s = %-12s connects: %s\n', tg{a}, getn(J{a}), strjoin(nb_names(J{a}), ' <-> '));
end
end

function dd = joint_depth(jb)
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

function nb = nbh(hb)
pc = get_param(hb, 'PortConnectivity'); nb = [];
for p = 1:numel(pc), nb = [nb; pc(p).SrcBlock(:); pc(p).DstBlock(:)]; end %#ok<AGROW>
nb = unique(nb(nb > 0));
end

function nm = nb_names(b)
nm = {};
for x = nbh(get_param(b, 'Handle'))'
    nm{end+1} = regexprep(get_param(x, 'Name'), 'SCARA_Robot.*$', ''); %#ok<AGROW>
end
end

function J = map_by_names(jb, isRev, isPri)
rv = find(isRev); sc = zeros(numel(rv),1);
for k = 1:numel(rv)
    tx = lower(strjoin(nb_names(jb{rv(k)}), ' '));
    if contains(tx,'tool') || contains(tx,'gripper'), sc(k) = 3;
    elseif contains(tx,'link2') || contains(tx,'arm_2'), sc(k) = 2;
    elseif contains(tx,'base') || contains(tx,'column'), sc(k) = 1; end
end
if ~isequal(sort(sc(:))', [1 2 3])
    error('Could not identify the joints automatically.');
end
J = {jb{rv(sc==1)}, jb{find(isPri,1)}, jb{rv(sc==2)}, jb{rv(sc==3)}};
end

function fix_geometry(mdl, roots, usePlaceholder)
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
        if isempty(regexpi(f, '\.(step|stp|stl)$', 'once')), continue; end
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
left = 0;  ph = '';
for i = 1:numel(ref)                  % store full paths so the saved model works anywhere
    [~, nm, ex] = fileparts(ref(i).file);  key = lower([nm ex]);
    if isKey(idx, key)
        setfile(ref(i), idx(key));
    elseif ~isfile(ref(i).file)
        left = left + 1;
        if usePlaceholder
            if isempty(ph), ph = fullfile(pwd, 'scara4_placeholder.stl'); write_cube_stl(ph, 0.01); end
            setfile(ref(i), ph);
        end
    end
end
fprintf('Geometry: %d parts, %d missing (placeholder cubes; dynamics unaffected).\n', numel(ref), left);
end

function setfile(r, full)
if r.quoted, set_param(r.blk, r.prm, ['''' full '''']); else, set_param(r.blk, r.prm, full); end
end

function write_cube_stl(fn, a)
V = a*[0 0 0;1 0 0;1 1 0;0 1 0;0 0 1;1 0 1;1 1 1;0 1 1] - a/2;
F = [1 3 2;1 4 3;5 6 7;5 7 8;1 2 6;1 6 5;2 3 7;2 7 6;3 4 8;3 8 7;4 1 5;4 5 8];
fid = fopen(fn, 'w'); fprintf(fid, 'solid cube\n');
for i = 1:size(F,1)
    p = V(F(i,:),:); nv = cross(p(2,:)-p(1,:), p(3,:)-p(1,:)); nv = nv/norm(nv);
    fprintf(fid, ' facet normal %g %g %g\n  outer loop\n', nv);
    fprintf(fid, '   vertex %g %g %g\n', p');
    fprintf(fid, '  endloop\n endfacet\n');
end
fprintf(fid, 'endsolid cube\n'); fclose(fid);
end
