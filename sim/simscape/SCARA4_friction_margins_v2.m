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
repoRoot = fileparts(fileparts(here));
if exist('scara4_paths', 'file') ~= 2 && isfile(fullfile(repoRoot, 'setup_paths.m'))
    addpath(repoRoot); setup_paths();
end
paths = scara4_paths();
if ~isfolder(paths.resultsDir), mkdir(paths.resultsDir); end
oldDir = cd(paths.resultsDir); cleanupObj = onCleanup(@() cd(oldDir)); %#ok<NASGU>

%% 1) Find and import the XML ---------------------------------------------
if isempty(XML_FILE) || ~isfile(XML_FILE)
    XML_FILE = paths.cadXml;
    if isempty(XML_FILE) || ~isfile(XML_FILE)
        error('No CAD .xml found (check scara4_paths or set XML_FILE).');
    end
end
fprintf('Importing %s ...\n', XML_FILE);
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
fix_geometry(MDL, paths.stepDirs, PLACEHOLDER_GEOMETRY);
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
saveas(fig, fullfile(paths.resultsDir, 'SCARA4_friction_margins.png'));
writetable(T, fullfile(paths.resultsDir, 'SCARA4_friction_margins.csv'));
save(fullfile(paths.resultsDir, 'SCARA4_friction_margins.mat'), 'T', 'tt', 'tauJ', 'need', 'Tav', 'wm', 'qi', 'qdi', 'qddi', 'CASES');
fprintf('Saved SCARA4_friction_margins.png / .csv / .mat in %s\n', paths.resultsDir);
% Shared Simscape helpers live in sim/simscape/lib/ (added by setup_paths).
