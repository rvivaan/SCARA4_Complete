%% SCARA4_friction_margins_v2.m
% Re-runs the SCARA4 CAD simulation (Simscape Multibody, inverse dynamics)
% and recalculates motor torque margins WITH friction, detent torque and
% the corrected 17HS4401 motor model (incl. speed-dependent torque limit).
%
% v2 changes:
%   - Z leadscrew confirmed: T8, 2 mm pitch x 4 starts = 8 mm lead, copper nut
%   - Leadscrew efficiency from thread geometry: 0.75 / 0.66 / 0.53
%   - J3 has its own (smaller) viscous friction coefficient
%   - Settings printed at start so you can confirm which file/values ran
%   - "Available" lines drawn in orange (visible on light and dark themes)
%
% Self-contained: does the XML import, joint auto-mapping, geometry fix,
% simulation and analysis. Does not need SCARA4_cad_torque.m.
%
% Needs : Simulink + Simscape + Simscape Multibody.
% Folder: put this script next to the exported .xml and its STEP files.
%
% Friction is added AFTER the simulation: the joint motion is prescribed,
% so friction (a function of speed) adds directly to the computed torque.
% Three friction cases are evaluated: Low / Typical / High (ASSUMED until
% measured on the real robot - replace them as you measure).

clear; clc; close all;

%% ======================= USER SETTINGS =======================
XML_FILE = '';                     % '' = find the .xml in this folder automatically
MODE     = 'torque';               % 'torque' | 'identify' (moves J1,Z,J2,J3 one by one)
JOINT_MAP = {};                    % {} = automatic. Else block names {J1, Z, J2, J3}
GRAVITY  = [0 0 -9.80665];         % XML world +Z is up
PLACEHOLDER_GEOMETRY = true;       % cubes for missing STEP files (torques unaffected)
MARGIN_REQ = 2.0;                  % pass/fail threshold on torque margin
AVAIL_COLOR = [1 0.55 0];          % colour of the "available torque" lines (orange)

% ---- Test path, relative to the exported pose [J1 rad, Z m, J2 rad, J3 rad]
% Simscape Z: +z_sim points DOWN (s_z = -1), so -0.020 = 20 mm UP.
% J2 = -95.6 deg is the fully straight arm (s_2 = -1, worst-case J1 inertia).
d = pi/180;  Q2S = 95.622*d;
WAYPOINTS = [ 0       0       0      0
              0       0       Q2S    0
              60*d   -0.020   Q2S    90*d
              0       0       0      0
              0       0      -Q2S    0
             -60*d   -0.010  -Q2S   -90*d
              0       0       0      0 ];
DWELL = 0.4;   DT = 1e-3;
VMAX  = [1.5 0.03 2 4];            % rad/s, m/s   (J1, Z, J2, J3)
AMAX  = [8   0.4  10 20];          % rad/s^2, m/s^2

% ---- Drive train
N_GEAR = [20 NaN 16 4.5];          % belt ratios (Z uses the leadscrew)
LEAD   = 8e-3;                     % T8, 2 mm pitch x 4 starts = 8 mm lead (confirmed)

% ---- Motors (J1, Z, J2 = 17HS4401 datasheet; J3 pancake = ASSUMED)
T_HOLD   = [0.40  0.40  0.40  0.13];      % holding torque [N*m], 2 phases at I_RATED
I_RATED  = [1.7   1.7   1.7   1.0];       % [A rms per phase]
R_PH     = [1.5   1.5   1.5   2.4];       % [ohm]   J3 ASSUMED
L_PH     = [2.8   2.8   2.8   3.0]*1e-3;  % [H]     J3 ASSUMED
J_ROTOR  = [54    54    54    54]*1e-7;   % [kg*m^2] J3 ASSUMED (conservative)
T_DETENT = [0.022 0.022 0.022 0.015];     % [N*m] datasheet max; J3 ASSUMED
I_RUN    = [1.0   1.0   1.0   0.7];       % TMC2209 IRUN [A rms]
V_SUPPLY = 24;                            % driver supply [V]          ASSUMED
ROTOR_TEETH = 50;  USTEP = 16;  FULLSTEPS = 200;  F_STEP_MAX = 25e3;

% ---- Friction cases (columns: Low, Typical, High)            ASSUMED
CASES   = {'Low','Typical','High'};
TC_J1   = [0.05  0.15  0.40];      % joint Coulomb friction [N*m]
TC_J2   = [0.02  0.06  0.15];
TC_J3   = [0.005 0.015 0.04];
B_ROT   = [0     0.005 0.02];      % joint viscous [N*m*s/rad] (J1, J2)
B_J3    = [0     0.0005 0.002];    % J3 viscous [N*m*s/rad] (light gripper joint)
FC_Z    = [2     5     15];        % Z linear bearing Coulomb [N]
B_Z     = [0     10    30];        % Z viscous [N*s/m]
ETA_Z   = [0.75  0.66  0.53];      % leadscrew efficiency: lubricated / typical / dry copper nut
ETA_BELT= [0.98  0.95  0.90];      % belt stage efficiency
TC_MOT  = [0.002 0.005 0.010];     % motor bearing friction [N*m]
W_S = 0.01;  V_S = 5e-4;  WM_S = 0.5;   % tanh smoothing speeds (rad/s, m/s, rad/s)
%% ==============================================================

TAG = {'J1','Z','J2','J3'};
MDL = 'SCARA4_friction';
fprintf('Running %s\n', mfilename('fullpath'));
fprintf('Settings: LEAD = %.0f mm, ETA_Z = %s, B_J3 = %s, IRUN = %s A\n\n', ...
    LEAD*1e3, mat2str(ETA_Z), mat2str(B_J3), mat2str(I_RUN));
here = fileparts(mfilename('fullpath')); if isempty(here), here = pwd; end
cd(here);

%% 1) Find and import the XML ---------------------------------------------
if isempty(XML_FILE) || ~isfile(XML_FILE)
    x = [dir(fullfile(here,'*.xml')); dir(fullfile(here,'*','*.xml'))];
    if isempty(x), error('No .xml found in %s or its subfolders.', here); end
    if numel(x) > 1
        fprintf('Several .xml files found:\n'); fprintf('  %s\n', x.name);
        error('Set XML_FILE at the top of the script.');
    end
    cd(x(1).folder); XML_FILE = x(1).name;
end
fprintf('Importing %s ...\n', fullfile(pwd, XML_FILE));
if bdIsLoaded(MDL), close_system(MDL, 0); end
if isfile([MDL '.slx']), delete([MDL '.slx']); end
try
    smimport(XML_FILE, 'ModelName', MDL);
catch
    h = smimport(XML_FILE); save_system(h, MDL);
end
load_system(MDL);
set_param(MDL, 'SimMechanicsOpenEditorOnUpdate', 'on');
mc = find_system(MDL, 'LookUnderMasks','all', 'FollowLinks','on', ...
    'RegExp','on', 'ReferenceBlock','Mechanism Configuration$');
try, set_param(mc{1}, 'GravityVector', mat2str(GRAVITY)); catch
    warning('Set gravity manually in the Mechanism Configuration block.'); end

%% 2) Find and map the joints ---------------------------------------------
jb = find_system(MDL, 'LookUnderMasks','all', 'FollowLinks','on', ...
    'RegExp','on', 'ReferenceBlock','Joints/(Revolute|Prismatic|Cylindrical) Joint$');
jtype = cellfun(@(b) regexp(get_param(b,'ReferenceBlock'), ...
    '(Revolute|Prismatic|Cylindrical)', 'match', 'once'), jb, 'UniformOutput', false);
fprintf('\nJoints found:\n');
for k = 1:numel(jb), fprintf('  %-10s %s\n', jtype{k}, jb{k}); end
if any(strcmp(jtype,'Cylindrical')), error('Z imported as Cylindrical - lock its rotation in SolidWorks.'); end
isRev = strcmp(jtype,'Revolute'); isPri = strcmp(jtype,'Prismatic');
if nnz(isRev) ~= 3 || nnz(isPri) ~= 1
    error('Expected 3 revolute + 1 prismatic, found %d + %d.', nnz(isRev), nnz(isPri));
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
end

%% 3) Trajectory -----------------------------------------------------------
if strcmpi(MODE, 'identify')
    amp = [30*d -0.015 30*d 60*d]; WP = zeros(9,4);
    for a = 1:4, WP(2*a,a) = amp(a); end
else
    WP = WAYPOINTS;
end
[t, q, qd, qdd] = make_traj(WP, VMAX, AMAX, DWELL, DT);
for a = 1:4, assignin('base', ['traj_' TAG{a}], [t q(:,a)]); end

%% 4) Rig joints, fix geometry, simulate ----------------------------------
for a = 1:4, rig_joint(J{a}, a == 2, TAG{a}); end
fix_geometry(MDL, {pwd, here, fileparts(here)}, PLACEHOLDER_GEOMETRY);
set_param(MDL, 'StopTime', num2str(t(end)), 'MaxStep', '1e-3', 'ReturnWorkspaceOutputs', 'on');
save_system(MDL);
fprintf('\nSimulating %.1f s ...\n', t(end));
out = sim(MDL);
if strcmpi(MODE, 'identify')
    fprintf('Identify run done: joints moved in the order J1, Z, J2, J3.\n'); return
end

s1 = out.get('tau_J1'); tt = s1.Time;
tauJ = zeros(numel(tt),4);
for a = 1:4
    s = out.get(['tau_' TAG{a}]);
    tauJ(:,a) = interp1(s.Time, squeeze(s.Data), tt, 'linear', 'extrap');
end
qi   = interp1(t, q,   tt, 'linear', 'extrap');
qdi  = interp1(t, qd,  tt, 'linear', 'extrap');
qddi = interp1(t, qdd, tt, 'linear', 'extrap');

%% 5) Checks ----------------------------------------------------------------
fprintf('\nStatic check: Z force = %.1f N (expect about -18.1), J1/J2/J3 = %.3f / %.3f / %.3f N*m\n', ...
    tauJ(1,2), tauJ(1,1), tauJ(1,3), tauJ(1,4));
Ieff = nan(1,4);
for a = [1 3 4], Ieff(a) = max(abs(tauJ(:,a))) / max(max(abs(qddi(:,a))), eps); end
fprintf('Effective inertia J1 / J2 / J3 = %.4f / %.4f / %.5f kg*m^2', Ieff([1 3 4]));
if Ieff(1) > Ieff(3) && Ieff(3) > Ieff(4), fprintf('  (mapping OK)\n');
else, fprintf('\n'); warning('Inertia not J1 > J2 > J3 - joint mapping may be wrong.'); end

% Which J2 sign is the straight arm? Compare J1 inertia during the two J1 swings.
Ipm = [NaN NaN]; sg = [1 -1];
for k = 1:2
    m = abs(qi(:,3) - sg(k)*Q2S) < 1e-3 & abs(qddi(:,1)) > 0.5*max(abs(qddi(:,1)));
    if any(m), Ipm(k) = median(abs(tauJ(m,1)) ./ abs(qddi(m,1))); end
end
fprintf('J1 inertia with q2_sim = +95.6 deg: %.4f, with -95.6 deg: %.4f kg*m^2\n', Ipm);
if all(isfinite(Ipm))
    [~, k] = max(Ipm);
    fprintf('-> Straight arm is q2_sim = %+.1f deg, so s_2 = %+d (CAD guide predicts 0.108 kg*m^2)\n', ...
        sg(k)*95.6, sg(k));
end

%% 6) Motor torque with friction, per case --------------------------------
Kt  = T_HOLD ./ (sqrt(2)*I_RATED);         % N*m per A (phase peak)
kz  = 2*pi/LEAD;                           % motor rad per metre of Z
nC  = numel(CASES); nT = numel(tt);
wm  = zeros(nT,4);
for a = [1 3 4], wm(:,a) = N_GEAR(a)*qdi(:,a); end
wm(:,2) = kz*qdi(:,2);

% Available torque vs speed: current limited by supply voltage against
% back-EMF and winding inductance (approximate).
Tav = zeros(nT,4);
for a = 1:4
    w  = abs(wm(:,a)); E = Kt(a)*w; we = ROTOR_TEETH*w;
    A  = R_PH(a)^2 + (we*L_PH(a)).^2; B = 2*R_PH(a)*E; C = E.^2 - V_SUPPLY^2;
    Imax = max((-B + sqrt(max(B.^2 - 4*A.*C, 0))) ./ (2*A), 0);
    Tav(:,a) = Kt(a) * min(sqrt(2)*I_RUN(a), Imax);
end

need = zeros(nT,4,nC); comp = zeros(4,4,nC);   % comp: load, inertia, friction, detent at worst point
res  = cell(4*nC, 9); r = 0;
TCJ  = [TC_J1; zeros(1,nC); TC_J2; TC_J3];      % rows J1, Z, J2, J3
for c = 1:nC
    for a = 1:4
        v = qdi(:,a); acc = qddi(:,a);
        if a == 2
            Ff  = FC_Z(c)*tanh(v/V_S) + B_Z(c)*v;      % opposes motion
            F   = tauJ(:,2) + Ff;
            drv = F.*v >= 0;                           % motor delivers power (incl. holding)
            tl  = F/kz .* (drv/ETA_Z(c) + ~drv*ETA_Z(c));
            tf  = Ff/kz .* (drv/ETA_Z(c) + ~drv*ETA_Z(c));
            ti  = J_ROTOR(a)*kz*acc;
        else
            N   = N_GEAR(a);
            if a == 4, bv = B_J3(c); else, bv = B_ROT(c); end
            Tf  = TCJ(a,c)*tanh(v/W_S) + bv*v;
            T   = tauJ(:,a) + Tf;
            drv = T.*v >= 0;
            tl  = T/N .* (drv/ETA_BELT(c) + ~drv*ETA_BELT(c));
            tf  = Tf/N .* (drv/ETA_BELT(c) + ~drv*ETA_BELT(c));
            ti  = J_ROTOR(a)*N*acc;
        end
        tm_f = TC_MOT(c)*tanh(wm(:,a)/WM_S);
        need(:,a,c) = abs(tl + ti + tm_f) + T_DETENT(a);     % detent as worst case
        mg = Tav(:,a) ./ need(:,a,c);
        [mmin, i] = min(mg);
        comp(:,a,c) = [abs(tl(i)-tf(i)); abs(ti(i)); abs(tf(i)+tm_f(i)); T_DETENT(a)];
        r = r + 1;
        res(r,:) = {CASES{c}, TAG{a}, 1e3*max(need(:,a,c)), 1e3*Tav(i,a), mmin, ...
            max(need(:,a,c))*I_RATED(a)/T_HOLD(a), I_RUN(a), ...
            max(abs(wm(:,a)))/(2*pi)*FULLSTEPS*USTEP/1e3, mmin >= MARGIN_REQ};
    end
end

%% 7) Report ---------------------------------------------------------------
T = cell2table(res, 'VariableNames', {'Case','Axis','MotorNeedPeak_mNm', ...
    'TavailAtWorst_mNm','MinMargin','Irms_required_A','IRUN_A','StepPeak_kHz','Pass'});
fprintf('\nMotor-side torque WITH friction + detent (margin = available / needed, worst instant)\n');
fprintf('%-8s %-3s %11s %11s %8s %9s %6s %9s %s\n', 'Case','Ax','Need[mNm]','Avail[mNm]', ...
    'Margin','Ireq[A]','IRUN','STEP[kHz]','');
for k = 1:height(T)
    fl = 'OK'; if ~T.Pass(k), fl = sprintf('<-- below %.1fx', MARGIN_REQ); end
    fprintf('%-8s %-3s %11.1f %11.0f %7.1fx %9.3f %6.2f %9.1f  %s\n', T.Case{k}, T.Axis{k}, ...
        T.MotorNeedPeak_mNm(k), T.TavailAtWorst_mNm(k), T.MinMargin(k), ...
        T.Irms_required_A(k), T.IRUN_A(k), T.StepPeak_kHz(k), fl);
    if mod(k,4) == 0, fprintf('\n'); end
end
fprintf('Breakdown at the worst instant, High case [mN*m]:\n');
fprintf('  %-3s %8s %8s %9s %7s\n', 'Ax','load','inertia','friction','detent');
for a = 1:4
    fprintf('  %-3s %8.1f %8.1f %9.1f %7.1f\n', TAG{a}, 1e3*comp(:,a,nC));
end
if any(max(abs(wm))/(2*pi)*FULLSTEPS*USTEP > F_STEP_MAX)
    warning('STEP rate above %.0f kHz on some axis.', F_STEP_MAX/1e3);
end
fprintf(['Notes: detent added at full datasheet max (worst case). Holding at standstill uses IRUN,\n' ...
         '       not IHOLD. J3 motor values and all friction values are ASSUMED.\n' ...
         '       Z leadscrew (8 mm lead) is NOT self-locking: keep drivers enabled.\n']);

%% 8) Plots and files -------------------------------------------------------
fig = figure('Name','SCARA4 margins with friction','Color','w','Position',[80 80 1150 750]);
try, theme(fig, 'light'); catch, end      % R2025a+ dark theme: force a light plot
col = [0.2 0.6 0.2; 0.1 0.4 0.8; 0.85 0.2 0.1];
for a = 1:4
    subplot(4,1,a); hold on; grid on;
    for c = 1:nC, plot(tt, 1e3*need(:,a,c), 'Color', col(c,:), 'LineWidth', 1.1); end
    plot(tt, 1e3*Tav(:,a), '--', 'Color', AVAIL_COLOR, 'LineWidth', 1.6);
    plot(tt, 1e3*Tav(:,a)/MARGIN_REQ, ':', 'Color', AVAIL_COLOR, 'LineWidth', 1.3);
    ylabel('mN\cdotm'); title([TAG{a} ' motor torque needed vs available']);
    if a == 1, legend([CASES, {'available', sprintf('available / %.0f', MARGIN_REQ)}], ...
            'Location','eastoutside'); end
end
xlabel('t [s]');
saveas(fig, 'SCARA4_friction_margins.png');
writetable(T, 'SCARA4_friction_margins.csv');
save('SCARA4_friction_margins.mat', 'T', 'tt', 'tauJ', 'need', 'Tav', 'wm', 'qi', 'qdi', 'qddi', 'CASES');
fprintf('Saved SCARA4_friction_margins.png / .csv / .mat\n');

%% ======================= LOCAL FUNCTIONS =======================
function n = getn(b), n = get_param(b, 'Name'); end

function [t, q, qd, qdd] = make_traj(WP, VMAX, AMAX, DWELL, dt)
nd = round(DWELL/dt);
q = repmat(WP(1,:), nd, 1); qd = zeros(nd,4); qdd = zeros(nd,4);
for k = 1:size(WP,1)-1
    D = WP(k+1,:) - WP(k,:);
    T = max([abs(D)*1.875./VMAX, sqrt(abs(D)*5.7735./AMAX), 0.2]);
    T = ceil(T/dt)*dt; s = (dt:dt:T)'/T;
    p = 10*s.^3 - 15*s.^4 + 6*s.^5;
    pd = (30*s.^2 - 60*s.^3 + 30*s.^4)/T;
    pdd = (60*s - 180*s.^2 + 120*s.^3)/T^2;
    q   = [q;   WP(k,:) + p*D; repmat(WP(k+1,:), nd, 1)];   %#ok<AGROW>
    qd  = [qd;  pd*D;          zeros(nd,4)];                %#ok<AGROW>
    qdd = [qdd; pdd*D;         zeros(nd,4)];                %#ok<AGROW>
end
t = (0:size(q,1)-1)'*dt;
end

function J = auto_map(jb, isRev, isPri)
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

function rig_joint(blk, isPrism, tag)
par = get_param(blk, 'Parent'); p0 = conn(blk);
set_dyn(blk, {'^MotionActuationMode$', 'MotionActuationMode$'}, 'InputMotion');
if isPrism, set_computed(blk, 'Force'); else, set_computed(blk, 'Torque'); end
p1 = conn(blk); qPort = setdiff(p1, p0);
if numel(qPort) ~= 1, ph = get_param(blk,'PortHandles'); qPort = ph.LConn(end); end
if isPrism, set_sense(blk, 'Force'); else, set_sense(blk, 'Torque'); end
p2 = conn(blk); fPort = setdiff(p2, p1);
if numel(fPort) ~= 1, ph = get_param(blk,'PortHandles'); fPort = ph.RConn(end); end
if isPrism, uIn = 'm'; uOut = 'N'; else, uIn = 'rad'; uOut = 'N*m'; end
pos = get_param(blk, 'Position'); x = pos(1); y = pos(2);
fw = add_block('simulink/Sources/From Workspace', [par '/traj_' tag], 'MakeNameUnique','on', ...
    'VariableName', ['traj_' tag], 'Interpolate','on', ...
    'OutputAfterFinalValue', 'Holding final value', 'Position', [x-330 y-60 x-250 y-40]);
sp = add_block('nesl_utility/Simulink-PS Converter', [par '/S2PS_' tag], 'MakeNameUnique','on', ...
    'Position', [x-200 y-60 x-170 y-40]);
set_param(sp, 'Unit', uIn);
try
    set_param(sp, 'FilteringAndDerivatives', 'filter', 'SimscapeFilterOrder', '2', ...
        'InputFilterTimeConstant', '0.004');
catch
    warning('Set 2nd-order input filtering on %s manually.', getfullname(sp));
end
ps = add_block('nesl_utility/PS-Simulink Converter', [par '/PS2S_' tag], 'MakeNameUnique','on', ...
    'Position', [x+180 y+60 x+210 y+80]);
set_param(ps, 'Unit', uOut);
tw = add_block('simulink/Sinks/To Workspace', [par '/tau_' tag], 'MakeNameUnique','on', ...
    'VariableName', ['tau_' tag], 'SaveFormat', 'Timeseries', 'Position', [x+250 y+60 x+330 y+80]);
hf = get_param(fw,'PortHandles'); hs = get_param(sp,'PortHandles');
hp = get_param(ps,'PortHandles'); ht = get_param(tw,'PortHandles');
add_line(par, hf.Outport(1), hs.Inport(1));
add_line(par, hs.RConn(1), qPort, 'autorouting','on');
add_line(par, fPort, hp.LConn(1), 'autorouting','on');
add_line(par, hp.Outport(1), ht.Inport(1));
end

function set_dyn(blk, patterns, value)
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

function set_computed(blk, kind)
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

function set_sense(blk, kind)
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

function h = conn(blk)
ph = get_param(blk, 'PortHandles'); h = [ph.LConn(:); ph.RConn(:)];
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
miss = arrayfun(@(r) ~isfile(r.file) && isempty(which(r.file)), ref);
fprintf('\nGeometry files: %d referenced, %d not found on the path.\n', numel(ref), nnz(miss));
if ~any(miss), return; end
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
left = 0;
for i = find(miss)
    [~, nm, ex] = fileparts(ref(i).file); key = lower([nm ex]);
    if isKey(idx, key), setfile(ref(i), idx(key)); miss(i) = false; else, left = left + 1; end
end
fprintf('  %d still missing after search.\n', left);
if left == 0, return; end
if ~usePlaceholder, error('Copy the STEP files next to the .xml.'); end
ph = fullfile(pwd, 'scara4_placeholder.stl'); write_cube_stl(ph, 0.01);
for i = find(miss), setfile(ref(i), ph); end
fprintf('  Placeholder cubes used (torques still use the XML masses).\n');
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
