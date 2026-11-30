%% SCARA4_cad_torque.m
% Visualise the SolidWorks SCARA4 assembly in MATLAB (Simscape Multibody)
% and compute joint torque -> motor torque -> driver current along a
% test trajectory, using the masses/inertias exported from CAD.
%
% Needs : Simulink + Simscape + Simscape Multibody (R2019b or newer).
% Folder: put this script in the SAME folder as the exported .xml AND the
%         geometry files (STEP) that Simscape Multibody Link wrote with it.
%
% MODE = 'view'     -> import + open Mechanics Explorer (static CAD view)
% MODE = 'identify' -> moves J1, Z, J2, J3 one at a time (2 s each) so you
%                      can check which imported joint is which axis
% MODE = 'torque'   -> runs the test trajectory, animates it, plots motor
%                      torque/current, prints margins and step rates
%
% Joint zero = CAD pose (same convention as the calibration package).

clear; clc; close all;

%% ======================= USER SETTINGS =======================
XML_FILE = 'SCARA4.xml';           % <-- name of your exported file
MODE     = 'torque';               % 'view' | 'identify' | 'torque'
GRAVITY  = [0 0 -9.80665];         % context file: assembly +Z up.
                                   % If SolidWorks "up" is Y use [0 -9.80665 0]

% Which imported joint block is which axis, order = {J1, Z, J2, J3}.
% Leave {} on the first run: the script lists the joints it found and
% guesses (prismatic = Z, revolutes in name order = J1, J2, J3).
% After MODE='identify' fill in the block names, e.g.
% JOINT_MAP = {'Revolute','Prismatic','Revolute1','Revolute2'};
JOINT_MAP = {};

% Test moves, relative to the CAD pose: [J1 rad, Z m, J2 rad, J3 rad]
% (check these stay inside your real joint limits)
WAYPOINTS = [ 0          0       0          0
              deg2rad(45) -0.020  deg2rad(-40) deg2rad(90)
              0          0       0          0
              deg2rad(-45) -0.010 deg2rad(40)  deg2rad(-90)
              0          0       0          0 ];
DWELL = 0.4;                       % s pause at each waypoint
DT    = 1e-3;                      % trajectory sample time [s]

% Where to look for the part geometry files (STEP/STL) written by the
% SolidWorks export. Searched recursively. Add more folders if needed.
GEOM_SEARCH = {fileparts(mfilename('fullpath')), ...
               fileparts(fileparts(mfilename('fullpath')))};
% If some geometry files still cannot be found, replace them with small
% placeholder cubes so the torque run still works. Masses and inertias come
% from the XML, so the torques are unaffected; only the 3-D view changes.
PLACEHOLDER_GEOMETRY = true;

% Limits from the context file (J1, Z, J2, J3)
VMAX = [1.5 0.03 2 4];             % rad/s, m/s
AMAX = [8   0.4  10 20];           % rad/s^2, m/s^2

% Drive train / motors (ASSUMED values marked)
N_GEAR   = [20 NaN 16 4.5];        % belt ratios (Z handled by leadscrew)
LEAD     = 8e-3;                   % T8 lead [m/rev]          ASSUMED
ETA_Z = [0.75 0.66 0.53];                    % leadscrew efficiency     ASSUMED
J_ROTOR  = [54 54 54 54]*1e-7;     % kg*m^2 (54 g*cm^2; J3 pancake ASSUMED)
T_RATED  = [0.40 0.40 0.40 0.13];  % holding torque [N*m] at I_RATED
I_RATED  = [1.7 1.7 1.7 1.0];      % rated phase current [A]
I_RUN    = [1.0 1.0 1.0 0.7];      % TMC2209 IRUN [A rms]
USTEP    = 16; FULLSTEPS = 200;
F_STEP_MAX = 25e3;                 % STEP pulse limit [Hz]
%% ==============================================================

TAG = {'J1','Z','J2','J3'};
[~, base] = fileparts(XML_FILE);
MDL = [base '_torque'];

%% 1) Import the CAD ------------------------------------------------------
if ~isfile(XML_FILE)
    here = fileparts(mfilename('fullpath'));
    if isempty(here), here = pwd; end
    cd(here);                                   % run from the script's folder
    if ~isfile(XML_FILE)
        x = [dir(fullfile(here,'*.xml')); dir(fullfile(here,'*','*.xml'))];
        if isempty(x)
            error(['No .xml file found in %s or its subfolders.\n' ...
                   'Copy the exported .xml (and its STEP files) into this folder.'], here);
        elseif numel(x) > 1
            fprintf('Several .xml files found:\n'); fprintf('  %s\n', x.name);
            error('Set XML_FILE at the top of the script to the right one.');
        end
        cd(x(1).folder);                        % STEP files sit next to the xml
        XML_FILE = x(1).name;
        fprintf('Using %s\n', fullfile(x(1).folder, XML_FILE));
    end
    [~, base] = fileparts(XML_FILE); MDL = [base '_torque'];
end
if bdIsLoaded(MDL), close_system(MDL, 0); end
if isfile([MDL '.slx']), delete([MDL '.slx']); end

fprintf('Importing %s ...\n', XML_FILE);
try
    smimport(XML_FILE, 'ModelName', MDL);
catch
    h = smimport(XML_FILE);            % older releases: no ModelName option
    save_system(h, MDL);
end
load_system(MDL);
set_param(MDL, 'SimMechanicsOpenEditorOnUpdate', 'on');   % Mechanics Explorer

% Gravity
mc = find_system(MDL, 'LookUnderMasks','all', 'FollowLinks','on', ...
    'RegExp','on', 'ReferenceBlock','Mechanism Configuration$');
try
    set_param(mc{1}, 'GravityVector', mat2str(GRAVITY));
    fprintf('Gravity set to %s\n', mat2str(GRAVITY));
catch
    warning('Could not set gravity automatically - set it in the Mechanism Configuration block.');
end

if strcmpi(MODE, 'view')
    set_param(MDL, 'SimulationCommand', 'update');   % opens Mechanics Explorer
    open_system(MDL);
    fprintf('CAD shown in Mechanics Explorer. Rotate/zoom with the mouse.\n');
    return
end

%% 2) Find and map the joints ---------------------------------------------
jb = find_system(MDL, 'LookUnderMasks','all', 'FollowLinks','on', ...
    'RegExp','on', 'ReferenceBlock','Joints/(Revolute|Prismatic|Cylindrical) Joint$');
jtype = cellfun(@(b) regexp(get_param(b,'ReferenceBlock'), ...
    '(Revolute|Prismatic|Cylindrical)', 'match', 'once'), jb, 'UniformOutput', false);

fprintf('\nJoints found in the imported model:\n');
for k = 1:numel(jb), fprintf('  %-12s %s\n', jtype{k}, jb{k}); end

if any(strcmp(jtype, 'Cylindrical'))
    error(['A Cylindrical joint was imported (Z mates allow rotation about the rod). ' ...
           'Replace it with a Prismatic Joint in the model, or add a mate that ' ...
           'locks the Z rotation in SolidWorks and re-export.']);
end
isRev = strcmp(jtype,'Revolute'); isPri = strcmp(jtype,'Prismatic');
if nnz(isRev) ~= 3 || nnz(isPri) ~= 1
    error('Expected 3 revolute + 1 prismatic joint, found %d + %d.', nnz(isRev), nnz(isPri));
end

if isempty(JOINT_MAP)
    J = auto_map(jb, isRev, isPri);
else
    J = cell(1,4);
    for a = 1:4
        hit = jb(strcmp(cellfun(@getn, jb, 'UniformOutput', false), JOINT_MAP{a}));
        if isempty(hit), error('JOINT_MAP entry "%s" not found.', JOINT_MAP{a}); end
        J{a} = hit{1};
    end
    fprintf('\nUsing JOINT_MAP: J1=%s, Z=%s, J2=%s, J3=%s\n', JOINT_MAP{:});
end

%% 3) Build the trajectory ------------------------------------------------
if strcmpi(MODE, 'identify')
    amp = [deg2rad(30) -0.015 deg2rad(30) deg2rad(60)];
    WP = zeros(9,4);
    for a = 1:4, WP(2*a,a) = amp(a); end
    fprintf('\nIDENTIFY: watch Mechanics Explorer. The joints move in the order J1, Z, J2, J3.\n');
else
    WP = WAYPOINTS;
end
[t, q, qd, qdd] = make_traj(WP, VMAX, AMAX, DWELL, DT);
tEnd = t(end);
for a = 1:4
    assignin('base', ['traj_' TAG{a}], [t q(:,a)]);
end

%% 4) Rig the joints: motion in, torque/force out -------------------------
for a = 1:4
    rig_joint(J{a}, a == 2, TAG{a});
end
set_param(MDL, 'StopTime', num2str(tEnd), 'MaxStep', '1e-3', ...
    'ReturnWorkspaceOutputs', 'on');
save_system(MDL);

%% 4b) Make sure every part geometry file can be found -------------------
fix_geometry(MDL, GEOM_SEARCH, PLACEHOLDER_GEOMETRY);
save_system(MDL);

%% 5) Simulate (Mechanics Explorer animates the CAD) ----------------------
fprintf('\nSimulating %.1f s ...\n', tEnd);
out = sim(MDL);
if strcmpi(MODE, 'identify')
    fprintf('Done. If the order was wrong, set JOINT_MAP and rerun.\n');
    return
end

%% 6) Joint -> motor torque -> current ------------------------------------
ts   = out.get('tau_J1'); tt = ts.Time;
tauJ = zeros(numel(tt),4);
for a = 1:4
    s = out.get(['tau_' TAG{a}]);
    tauJ(:,a) = interp1(s.Time, squeeze(s.Data), tt, 'linear', 'extrap');
end
qd_i  = interp1(t, qd,  tt, 'linear', 'extrap');
qdd_i = interp1(t, qdd, tt, 'linear', 'extrap');

% Sanity check of gravity direction and exported masses
fprintf('\nStatic check at t = 0 (CAD pose):\n');
fprintf('  Z force = %.1f N  (expect about 1.83 kg x 9.81 = 18 N)\n', tauJ(1,2));
fprintf('  J1/J2/J3 torque = %.3f / %.3f / %.3f N*m (expect about 0, vertical axes)\n', ...
    tauJ(1,1), tauJ(1,3), tauJ(1,4));
if abs(tauJ(1,2)) < 2 || max(abs(tauJ(1,[1 3 4]))) > 0.05
    warning('Gravity direction or CAD masses look wrong - check GRAVITY and SolidWorks materials.');
end

tauM  = zeros(size(tauJ));  wM = zeros(size(tauJ));
for a = [1 3 4]
    tauM(:,a) = tauJ(:,a)/N_GEAR(a) + J_ROTOR(a)*N_GEAR(a)*qdd_i(:,a);
    wM(:,a)   = N_GEAR(a)*qd_i(:,a);                       % rad/s
end
kz = 2*pi/LEAD;                                            % motor rad per m
tauM(:,2) = abs(tauJ(:,2))/(kz*ETA_Z) + J_ROTOR(2)*kz*abs(qdd_i(:,2));  % conservative
wM(:,2)   = kz*qd_i(:,2);

I_pk   = abs(tauM) .* (I_RATED./T_RATED);                  % A peak
I_rms  = I_pk/sqrt(2);
T_avail = T_RATED .* I_RUN*sqrt(2) ./ I_RATED;             % N*m at IRUN
f_step = abs(wM)/(2*pi)*FULLSTEPS*USTEP;                   % Hz

%% 6b) Sanity check of the joint mapping ---------------------------------
% Effective inertia seen by each rotary joint = peak torque / peak accel.
% For a SCARA it must fall from base to tool: J1 > J2 > J3.
Ieff = nan(1,4);
for a = [1 3 4]
    Ieff(a) = max(abs(tauJ(:,a))) / max(max(abs(qdd_i(:,a))), eps);
end
fprintf('\nEffective inertia: J1 = %.4f, J2 = %.4f, J3 = %.4f kg*m^2\n', Ieff([1 3 4]));
if ~(Ieff(1) > Ieff(3) && Ieff(3) > Ieff(4))
    warning(['Inertia does not fall J1 > J2 > J3, so the joint mapping is probably wrong. ' ...
             'Run MODE=''identify'' and set JOINT_MAP by hand.']);
else
    fprintf('Mapping check passed (J1 > J2 > J3).\n');
end

%% 7) Report ---------------------------------------------------------------
fprintf('\n%-4s %12s %12s %10s %10s %8s %12s\n', 'Axis', 'Joint peak', ...
    'Motor peak', 'I_rms req', 'T avail', 'Margin', 'STEP peak');
for a = 1:4
    u = 'N*m'; if a == 2, u = 'N  '; end
    pk = max(abs(tauM(:,a)));
    fprintf('%-4s %8.3f %s %9.1f mNm %8.3f A %7.0f mNm %7.1fx %9.1f kHz\n', TAG{a}, ...
        max(abs(tauJ(:,a))), u, 1e3*pk, max(I_rms(:,a)), 1e3*T_avail(a), ...
        T_avail(a)/pk, max(f_step(:,a))/1e3);
end
if any(max(f_step) > F_STEP_MAX)
    warning('STEP rate above %.0f kHz on: %s', F_STEP_MAX/1e3, strjoin(TAG(max(f_step) > F_STEP_MAX), ', '));
end
fprintf('Note: friction and tip loads are not in this run (the CAD model has no friction).\n');

figure('Name','SCARA4 motor torque / current','Color','w','Position',[100 100 1100 700]);
for a = 1:4
    subplot(4,2,2*a-1);
    plot(tt, 1e3*tauM(:,a), 'LineWidth', 1.2); hold on;
    yline( 1e3*T_avail(a), 'r--'); yline(-1e3*T_avail(a), 'r--');
    grid on; ylabel('mN\cdotm'); title([TAG{a} ' motor torque']);
    subplot(4,2,2*a);
    plot(tt, I_rms(:,a), 'LineWidth', 1.2); hold on; yline(I_RUN(a), 'r--');
    grid on; ylabel('A rms'); title([TAG{a} ' required current (red = IRUN)']);
end
xlabel(subplot(4,2,7), 't [s]'); xlabel(subplot(4,2,8), 't [s]');
saveas(gcf, 'SCARA4_cad_torque.png');
save('SCARA4_cad_torque_results.mat', 'tt', 'tauJ', 'tauM', 'I_rms', 'f_step', 'T_avail', 't', 'q', 'qd', 'qdd');
fprintf('Saved SCARA4_cad_torque.png and SCARA4_cad_torque_results.mat\n');

%% ======================= LOCAL FUNCTIONS =======================
function n = getn(b), n = get_param(b, 'Name'); end

function J = auto_map(jb, isRev, isPri)
% Work out which imported joint is J1/Z/J2/J3 from the model itself.
% Method 1: count joints between the World Frame and each joint
%           (base joint = 1, Z = 2, elbow = 3, tool = 4).
% Method 2 (fallback): names of the bodies each joint connects
%           (base/column -> J1, z_carriage/link2 -> J2, link2/tool -> J3).
J = {};
try
    d = joint_depth(jb);
    rv = find(isRev); [dr, o] = sort(d(rv)); rv = rv(o);
    pz = find(isPri, 1);
    if all(isfinite(d)) && numel(unique(dr)) == 3
        J = {jb{rv(1)}, jb{pz}, jb{rv(2)}, jb{rv(3)}};
        fprintf('\nJoint order found from the kinematic chain (joints from ground: %s, Z %d).\n', ...
            mat2str(dr(:)'), d(pz));
        if ~(d(pz) > dr(1) && d(pz) < dr(3))
            warning('Z is not between J1 and J3 in the chain - check the mapping.');
        end
    end
catch err
    fprintf('\nChain search failed (%s).\n', err.message);
end
if isempty(J)
    J = map_by_names(jb, isRev, isPri);
end
tg = {'J1','Z','J2','J3'};
for a = 1:4
    fprintf('  %-2s = %-12s connects: %s\n', tg{a}, getn(J{a}), strjoin(nb_names(J{a}), ' <-> '));
end
end

function d = joint_depth(jb)
par = get_param(jb{1}, 'Parent');
if ~all(strcmp(cellfun(@(b) get_param(b,'Parent'), jb, 'UniformOutput', false), par))
    error('joints are in different subsystems');
end
blk = find_system(par, 'SearchDepth', 1, 'LookUnderMasks', 'all', 'Type', 'Block');
blk = blk(~strcmp(blk, par));
h = cell2mat(get_param(blk, 'Handle'));
n = numel(h); A = false(n);
for i = 1:n
    for j = nbh(h(i))'
        k = find(h == j, 1);
        if ~isempty(k), A(i,k) = true; A(k,i) = true; end
    end
end
jh = cell2mat(get_param(jb, 'Handle'));
isJ = ismember(h, jh);
ref = cell(n,1);
for i = 1:n
    try, ref{i} = get_param(h(i), 'ReferenceBlock'); catch, ref{i} = ''; end
end
s0 = find(~cellfun(@isempty, regexp(ref, 'World Frame$', 'once')));
if isempty(s0)
    s0 = find(~cellfun(@isempty, regexpi(blk, '/base[^/]*$', 'once')));
end
if isempty(s0), error('no World Frame or base body found'); end
dist = inf(n,1); dist(s0) = isJ(s0); done = false(n,1);
for it = 1:n                                  % Dijkstra, joint = cost 1
    c = dist; c(done) = inf; [m, u] = min(c);
    if isinf(m), break; end
    done(u) = true;
    for v = find(A(u,:))
        nd = dist(u) + isJ(v);
        if nd < dist(v), dist(v) = nd; end
    end
end
d = arrayfun(@(x) dist(h == x), jh);
end

function nb = nbh(hb)
pc = get_param(hb, 'PortConnectivity'); nb = [];
for p = 1:numel(pc)
    nb = [nb; pc(p).SrcBlock(:); pc(p).DstBlock(:)]; %#ok<AGROW>
end
nb = unique(nb(nb > 0));
end

function nm = nb_names(b)
nm = {};
for x = nbh(get_param(b, 'Handle'))'
    nm{end+1} = regexprep(get_param(x, 'Name'), 'SCARA_Robot.*$', ''); %#ok<AGROW>
end
end

function J = map_by_names(jb, isRev, isPri)
fprintf('\nMapping joints by the names of the bodies they connect.\n');
rv = find(isRev); sc = zeros(numel(rv),1);
for k = 1:numel(rv)
    t = lower(strjoin(nb_names(jb{rv(k)}), ' '));
    if contains(t, 'tool') || contains(t, 'gripper'), sc(k) = 3;
    elseif contains(t, 'link2') || contains(t, 'arm_2'), sc(k) = 2;
    elseif contains(t, 'base') || contains(t, 'column'), sc(k) = 1;
    end
end
if ~isequal(sort(sc(:))', [1 2 3])
    error(['Could not identify the joints automatically. Run MODE=''identify'' and set ' ...
           'JOINT_MAP by hand (order J1, Z, J2, J3).']);
end
J = {jb{rv(sc==1)}, jb{find(isPri,1)}, jb{rv(sc==2)}, jb{rv(sc==3)}};
end

function [t, q, qd, qdd] = make_traj(WP, VMAX, AMAX, DWELL, dt)
% Synchronised quintic moves between waypoints, with dwells.
nd = round(DWELL/dt);
q = repmat(WP(1,:), nd, 1); qd = zeros(nd,4); qdd = zeros(nd,4);
for k = 1:size(WP,1)-1
    D = WP(k+1,:) - WP(k,:);
    T = max([abs(D)*1.875./VMAX, sqrt(abs(D)*5.7735./AMAX), 0.2]);  % quintic peaks
    T = ceil(T/dt)*dt;
    s = (dt:dt:T)'/T;
    p   = 10*s.^3 - 15*s.^4 + 6*s.^5;
    pd  = (30*s.^2 - 60*s.^3 + 30*s.^4)/T;
    pdd = (60*s - 180*s.^2 + 120*s.^3)/T^2;
    q   = [q;   WP(k,:) + p*D;  repmat(WP(k+1,:), nd, 1)];   %#ok<AGROW>
    qd  = [qd;  pd*D;           zeros(nd,4)];                %#ok<AGROW>
    qdd = [qdd; pdd*D;          zeros(nd,4)];                %#ok<AGROW>
end
t = (0:size(q,1)-1)'*dt;
end

function rig_joint(blk, isPrism, tag)
% Joint: motion from input, torque/force computed and sensed.
par = get_param(blk, 'Parent');
p0  = conn(blk);
% Parameter names differ between Simscape Multibody releases, so look
% them up on the block instead of hard-coding them.
set_dyn(blk, {'^MotionActuationMode$', 'MotionActuationMode$'}, 'InputMotion');
if isPrism
    set_computed(blk, 'Force');
else
    set_computed(blk, 'Torque');
end
p1 = conn(blk);
qPort = setdiff(p1, p0);
if numel(qPort) ~= 1, ph = get_param(blk,'PortHandles'); qPort = ph.LConn(end); end
if isPrism, set_sense(blk, 'Force'); else, set_sense(blk, 'Torque'); end
p2 = conn(blk);
fPort = setdiff(p2, p1);
if numel(fPort) ~= 1, ph = get_param(blk,'PortHandles'); fPort = ph.RConn(end); end

if isPrism, uIn = 'm'; uOut = 'N'; else, uIn = 'rad'; uOut = 'N*m'; end
pos = get_param(blk, 'Position'); x = pos(1); y = pos(2);

fw = add_block('simulink/Sources/From Workspace', [par '/traj_' tag], 'MakeNameUnique','on', ...
    'VariableName', ['traj_' tag], 'Interpolate','on', ...
    'OutputAfterFinalValue', 'Holding final value', 'Position', [x-330 y-60 x-250 y-40]);
sp = add_block('nesl_utility/Simulink-PS Converter', [par '/S2PS_' tag], 'MakeNameUnique','on', ...
    'Position', [x-200 y-60 x-170 y-40]);
set_param(sp, 'Unit', uIn);
try   % second-order filter gives the joint q, qd, qdd
    set_param(sp, 'FilteringAndDerivatives', 'filter', 'SimscapeFilterOrder', '2', ...
                  'InputFilterTimeConstant', '0.004');
catch
    warning('Set "Filter input, derivatives calculated" (2nd order) on %s manually.', getfullname(sp));
end
ps = add_block('nesl_utility/PS-Simulink Converter', [par '/PS2S_' tag], 'MakeNameUnique','on', ...
    'Position', [x+180 y+60 x+210 y+80]);
set_param(ps, 'Unit', uOut);
tw = add_block('simulink/Sinks/To Workspace', [par '/tau_' tag], 'MakeNameUnique','on', ...
    'VariableName', ['tau_' tag], 'SaveFormat', 'Timeseries', 'Position', [x+250 y+60 x+330 y+80]);

hf = get_param(fw,'PortHandles'); hs = get_param(sp,'PortHandles');
hp = get_param(ps,'PortHandles'); ht = get_param(tw,'PortHandles');
add_line(par, hf.Outport(1), hs.Inport(1));
add_line(par, hs.RConn(1),  qPort,          'autorouting','on');
add_line(par, fPort,        hp.LConn(1),    'autorouting','on');
add_line(par, hp.Outport(1), ht.Inport(1));
end

function fix_geometry(mdl, roots, usePlaceholder)
% Find every block parameter that points to a geometry file, locate the
% missing files by name in the search folders, and repoint them with a
% full path. Anything still missing gets a placeholder cube (optional).
blks = find_system(mdl, 'LookUnderMasks','all', 'FollowLinks','on', 'Type','Block');
ref = struct('blk',{},'prm',{},'file',{},'quoted',{});
for k = 1:numel(blks)
    try, dp = get_param(blks{k}, 'DialogParameters'); catch, continue; end
    if isempty(dp), continue; end
    n = fieldnames(dp);
    n = n(~cellfun(@isempty, regexpi(n, 'File(Name)?$', 'once')));
    for j = 1:numel(n)
        v = get_param(blks{k}, n{j});
        if ~ischar(v), continue; end
        f = strtrim(v); q = numel(f) > 1 && f(1) == '''' && f(end) == '''';
        if q, f = f(2:end-1); end
        if isempty(regexpi(f, '\.(step|stp|stl|igs|iges|sldprt)$', 'once')), continue; end
        ref(end+1) = struct('blk',blks{k},'prm',n{j},'file',f,'quoted',q); %#ok<AGROW>
    end
end
if isempty(ref), return; end
miss = arrayfun(@(r) ~isfile(r.file) && isempty(which(r.file)), ref);
fprintf('\nGeometry files: %d referenced, %d not found on the path.\n', numel(ref), nnz(miss));
if ~any(miss), return; end

% Index every geometry file under the search folders by lower-case name
idx = containers.Map();
for r = 1:numel(roots)
    if ~isfolder(roots{r}), continue; end
    for e = {'*.step','*.stp','*.STEP','*.STP','*.stl','*.STL'}
        d = dir(fullfile(roots{r}, '**', e{1}));
        for i = 1:numel(d)
            key = lower(d(i).name);
            if ~isKey(idx, key), idx(key) = fullfile(d(i).folder, d(i).name); end
        end
    end
end

found = 0; left = {};
for i = find(miss)
    [~, nm, ex] = fileparts(ref(i).file);
    key = lower([nm ex]);
    if isKey(idx, key)
        setfile(ref(i), idx(key)); found = found + 1;
    else
        left{end+1} = ref(i).file; %#ok<AGROW>
    end
end
fprintf('  Located %d of them in the search folders.\n', found);
if isempty(left), return; end

fprintf('  Still missing (%d), first few:\n', numel(left));
fprintf('    %s\n', left{1:min(8,end)});
if ~usePlaceholder
    error(['Copy the STEP files from the SolidWorks export into the same folder as the ' ...
           '.xml, or set PLACEHOLDER_GEOMETRY = true.']);
end
ph = fullfile(pwd, 'scara4_placeholder.stl');
write_cube_stl(ph, 0.01);
for i = find(miss)
    if ~isfile(strrep(get_param(ref(i).blk, ref(i).prm), '''', ''))
        setfile(ref(i), ph);
        it = '';
        try, it = get_param(ref(i).blk, 'InertiaType'); catch, end
        if ~isempty(it) && ~isempty(regexpi(it, 'geometry', 'once'))
            warning('%s calculates mass from geometry - its placeholder mass will be wrong.', ref(i).blk);
        end
    end
end
fprintf(['  Used placeholder cubes for the missing parts. Torques still use the CAD\n' ...
         '  masses from the XML; only the 3-D view shows cubes for those parts.\n']);
end

function setfile(r, full)
if r.quoted, set_param(r.blk, r.prm, ['''' full '''']);
else,        set_param(r.blk, r.prm, full); end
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

function set_computed(blk, kind)
% Set the force/torque actuation of a joint to "automatically computed".
% Found by the parameter's allowed values, not its name, because the name
% differs between releases and joint types.
dp = get_param(blk, 'DialogParameters');
names = fieldnames(dp);
for k = 1:numel(names)
    nm = names{k};
    if ~isfield(dp.(nm), 'Enum') || isempty(regexpi(nm, 'Actuat', 'once')) ...
            || ~isempty(regexpi(nm, 'Motion', 'once'))
        continue
    end
    en = dp.(nm).Enum;
    i = find(~cellfun(@isempty, regexpi(en, 'Comput', 'once')), 1);
    if isempty(i), continue; end
    set_param(blk, nm, en{i});
    fprintf('  %s: %s = %s\n', get_param(blk,'Name'), nm, en{i});
    return
end
fprintf('\nParameters on %s (name = value  [allowed]):\n', getfullname(blk));
for k = 1:numel(names)
    nm = names{k}; ex = '';
    if isfield(dp.(nm), 'Enum'), ex = ['  [' strjoin(dp.(nm).Enum, ' | ') ']']; end
    fprintf('  %-40s = %s%s\n', nm, num2str(get_param(blk, nm)), ex);
end
error('No "computed %s" option found - paste the list printed ABOVE this error.', lower(kind));
end

function set_dyn(blk, patterns, value)
% Find the block's dialog parameter whose name matches the first pattern
% that hits (case-insensitive) and set it. Lists the options on failure.
dp = get_param(blk, 'DialogParameters');
names = fieldnames(dp);
for k = 1:numel(patterns)
    hit = names(~cellfun(@isempty, regexpi(names, patterns{k}, 'once')));
    hit = hit(~contains(hit, {'Total','Constraint'}, 'IgnoreCase', true));
    if isempty(hit), continue; end
    nm = hit{1};
    try
        set_param(blk, nm, value);
        return
    catch err
        opts = '';
        if isfield(dp.(nm), 'Enum'), opts = strjoin(dp.(nm).Enum, ', '); end
        error('Could not set %s = %s on %s.\nAllowed: %s\n%s', ...
            nm, value, getfullname(blk), opts, err.message);
    end
end
fprintf('\nParameters available on %s:\n', getfullname(blk));
fprintf('  %s\n', names{:});
error('No parameter matching "%s" - send this list so the name can be fixed.', patterns{1});
end

function set_sense(blk, kind)
% Turn on actuator torque/force sensing. Picks the on/off parameter whose
% name mentions Torque (or Force), preferring names with "Actuat"/"Sens".
dp = get_param(blk, 'DialogParameters');
names = fieldnames(dp);
isBool = false(size(names));
for k = 1:numel(names)
    v = get_param(blk, names{k});
    isBool(k) = ischar(v) && any(strcmpi(v, {'on','off'}));
end
c = names(isBool & ~cellfun(@isempty, regexpi(names, kind, 'once')));
c = c(cellfun(@isempty, regexpi(c, ...
    'Mode|Total|Constraint|Limit|Spring|Damp|Internal|Friction|Bound', 'once')));
if isempty(c)
    fprintf('\nParameters available on %s:\n', getfullname(blk));
    for k = 1:numel(names)
        fprintf('  %-45s = %s\n', names{k}, num2str(get_param(blk, names{k})));
    end
    error('No on/off %s-sensing parameter found - paste the list printed ABOVE this error.', kind);
end
score = ~cellfun(@isempty, regexpi(c, 'Actuat', 'once')) * 2 + ...
        ~cellfun(@isempty, regexpi(c, 'Sens', 'once'));
[~, i] = max(score);
set_param(blk, c{i}, 'on');
fprintf('  %s: sensing via %s\n', get_param(blk,'Name'), c{i});
end

function h = conn(blk)
ph = get_param(blk, 'PortHandles');
h  = [ph.LConn(:); ph.RConn(:)];
end
