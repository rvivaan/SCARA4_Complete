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
XML_FILE = '';                     % '' = use scara4_paths().cadXml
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
% SolidWorks export (empty = scara4_paths().stepDirs).
GEOM_SEARCH = {};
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
ETA_Z    = 0.6;                    % leadscrew efficiency     ASSUMED
J_ROTOR  = [54 54 54 54]*1e-7;     % kg*m^2 (54 g*cm^2; J3 pancake ASSUMED)
T_RATED  = [0.40 0.40 0.40 0.13];  % holding torque [N*m] at I_RATED
I_RATED  = [1.7 1.7 1.7 1.0];      % rated phase current [A]
I_RUN    = [1.0 1.0 1.0 0.7];      % TMC2209 IRUN [A rms]
USTEP    = 16; FULLSTEPS = 200;
F_STEP_MAX = 25e3;                 % STEP pulse limit [Hz]
%% ==============================================================

here = fileparts(mfilename('fullpath')); if isempty(here), here = pwd; end
repoRoot = fileparts(fileparts(here));
if exist('scara4_paths', 'file') ~= 2 && isfile(fullfile(repoRoot, 'setup_paths.m'))
    addpath(repoRoot); setup_paths();
end
paths = scara4_paths();
if isempty(GEOM_SEARCH), GEOM_SEARCH = paths.stepDirs; end
if isempty(XML_FILE), XML_FILE = paths.cadXml; end
if isempty(XML_FILE) || ~isfile(XML_FILE)
    error('No CAD .xml found (check scara4_paths or set XML_FILE).');
end
if ~isfolder(paths.resultsDir), mkdir(paths.resultsDir); end
oldDir = cd(paths.resultsDir); cleanupObj = onCleanup(@() cd(oldDir)); %#ok<NASGU>

TAG = {'J1','Z','J2','J3'};
[~, base] = fileparts(XML_FILE);
MDL = [base '_torque'];

%% 1) Import the CAD ------------------------------------------------------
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
saveas(gcf, fullfile(paths.resultsDir, 'SCARA4_cad_torque.png'));
save(fullfile(paths.resultsDir, 'SCARA4_cad_torque_results.mat'), 'tt', 'tauJ', 'tauM', 'I_rms', 'f_step', 'T_avail', 't', 'q', 'qd', 'qdd');
fprintf('Saved SCARA4_cad_torque.png and SCARA4_cad_torque_results.mat in %s\n', paths.resultsDir);
% Shared Simscape helpers live in sim/simscape/lib/ (added by setup_paths).
