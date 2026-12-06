%% SCARA4_static_torque.m
% STATIC motor torque at many points of the workspace, using the CAD model
% (Simscape Multibody import of the SolidWorks .xml) for the gravity load.
%
% How it works
%   1. Builds an x-y grid over the reachable workspace (J3-axis position, CAD
%      frame) at a few Z heights, and solves the IK for each point.
%   2. Imports the .xml, prescribes the joint motion and visits every point in
%      one simulation. At each point the robot dwells (q_dot = q_ddot = 0), so the
%      computed joint torque/force there is the pure static (gravity) load from
%      the CAD masses.
%   3. Adds, after the simulation (worst case, all in the same direction):
%        - an optional tip force: horizontal F_TIP_H in the worst direction
%          (tau = F * lever arm) and vertical F_TIP_V (added to the Z lift)
%        - breakaway (Coulomb) friction, Low / Typical / High cases
%        - motor bearing friction and detent torque
%      and reflects everything to the motor through the belts / leadscrew.
%   4. Margin = available standstill torque (at IRUN) / needed torque.
%
% Notes
%   - J1, J2, J3 are vertical axes, so gravity gives (almost) no torque about
%     them; whatever the CAD gives (e.g. from small axis tilts) is included.
%     Static load on those axes is set by friction, detent and the tip force.
%   - Z is lifting the moving mass (about 18.1 N) through the leadscrew. The
%     leadscrew is NOT self-locking: keep the drivers enabled.
%   - In rigid-body statics the Z height does not change any torque; the extra
%     Z levels confirm this.
%   - Friction values, J3 motor values, tip forces and joint limits are ASSUMED.
%
% Needs : Simulink + Simscape + Simscape Multibody.
% Folder: put this script next to the exported .xml and its STEP files.
% Output: SCARA4_static_torque.png / _margin.png / .csv / .mat (and the
%         generated model SCARA4_static_cad_torque.slx, rebuilt on every run).

clear; clc; close all;

%% ======================= USER SETTINGS =======================
XML_FILE  = '';                    % '' = find the .xml in this folder automatically
MODE      = 'static';              % 'static' | 'identify' (moves J1,Z,J2,J3 one by one)
JOINT_MAP = {};                    % {} = automatic. Else block names {J1, Z, J2, J3}
GRAVITY   = [0 0 -9.80665];        % XML world +Z is up
PLACEHOLDER_GEOMETRY = true;       % cubes for missing STEP files (torques unaffected)
MARGIN_REQ = 2.0;                  % pass/fail threshold on torque margin

% ---- Geometry and joint conventions (CAD frame, README section 5)
L1 = 0.2280;  L2 = 0.1365;         % link lengths [m]
J1XY = [0.0425 0];                 % J1 axis position [m]
Q1_0 = 88.295;  Q2_0 = -95.622;    % joint zero = exported SolidWorks pose [deg]
S_1 = +1;                          % J1 sign (q1_cad = Q1_0 + S_1*q1_sim). TODO: confirm with MODE='identify'
S_2 = -1;                          % q2_sim = -95.6 deg is the straight arm
S_Z = -1;                          % +z_sim points DOWN

% ---- Workspace points
GRID_MM    = 30;                   % x-y grid spacing [mm] (smaller = more points, longer run)
Z_UP_MM    = [0 10 20];            % Z heights ABOVE the exported pose [mm]
ELBOW      = -1;                   % IK branch: sign of the elbow angle q2_cad (-1 or +1). TODO: confirm
Q1_LIM     = [-90 90];             % J1 limits, absolute arm-1 angle from +x [deg]  ASSUMED
Q2_LIM     = [-150 150];           % elbow limits, 0 = straight arm [deg]           ASSUMED
J3_SIM_DEG = 0;                    % J3 held at this angle from the exported pose [deg]
TOOL_LEN   = 0;                    % J3 axis -> nozzle distance [m] (adds to the lever arms) ASSUMED

% ---- Static external loads (0 = off)                          ASSUMED
F_TIP_H = 2.0;                     % horizontal tip force, worst direction [N]
F_TIP_V = 5.0;                     % vertical tip force, added to the Z lift [N]

% ---- Path through the points (only needs to be smooth; inertia is not used)
VMAX = [3   0.05  4   6];          % rad/s, m/s   (J1, Z, J2, J3)
AMAX = [30  0.5   40  60];         % rad/s^2, m/s^2
TMIN = 0.10;                       % minimum move time between points [s]
DWELL = 0.10;                      % hold time at each point [s]
SAMPLE_WIN = 0.04;                 % torque is read over the last part of the dwell [s]
DT = 1e-3;  MAX_STEP = 2e-3;

% ---- Drive train
N_GEAR = [20 NaN 16 4.5];          % belt ratios (Z uses the leadscrew)
LEAD   = 8e-3;                     % T8, 2 mm pitch x 4 starts = 8 mm lead

% ---- Motors (J1, Z, J2 = 17HS4401 datasheet; J3 pancake = ASSUMED)
T_HOLD   = [0.40  0.40  0.40  0.13];      % holding torque [N*m], 2 phases at I_RATED
I_RATED  = [1.7   1.7   1.7   1.0];       % [A rms per phase]
T_DETENT = [0.022 0.022 0.022 0.015];     % [N*m] datasheet max; J3 ASSUMED
I_RUN    = [1.0   1.0   1.0   0.7];       % TMC2209 IRUN [A rms]

% ---- Friction cases (columns: Low, Typical, High)            ASSUMED
CASES   = {'Low','Typical','High'};
TC_J1   = [0.05  0.15  0.40];      % joint breakaway friction [N*m]
TC_J2   = [0.02  0.06  0.15];
TC_J3   = [0.005 0.015 0.04];
FC_Z    = [2     5     15];        % Z linear bearing breakaway [N]
ETA_Z   = [0.75  0.66  0.53];      % leadscrew efficiency: lubricated / typical / dry copper nut
ETA_BELT= [0.98  0.95  0.90];      % belt stage efficiency
TC_MOT  = [0.002 0.005 0.010];     % motor bearing friction [N*m]
%% ==============================================================

TAG = {'J1','Z','J2','J3'};
MDL = 'SCARA4_static_cad_torque';   % must differ from this script's name
d = pi/180;
fprintf('Running %s\n', mfilename('fullpath'));
fprintf('Settings: grid %g mm, Z up %s mm, elbow %+d, F_tip H/V = %.1f / %.1f N, IRUN = %s A\n\n', ...
    GRID_MM, mat2str(Z_UP_MM), ELBOW, F_TIP_H, F_TIP_V, mat2str(I_RUN));
here = fileparts(mfilename('fullpath')); if isempty(here), here = pwd; end
cd(here);

%% 1) Workspace points and IK ---------------------------------------------
R = L1 + L2;  h = GRID_MM*1e-3;
[gx, gy] = meshgrid(J1XY(1) + (-R:h:R), J1XY(2) + (-R:h:R));
gx = gx(:); gy = gy(:);
dx = gx - J1XY(1); dy = gy - J1XY(2); rr = hypot(dx, dy);
c2 = (rr.^2 - L1^2 - L2^2) / (2*L1*L2);
ok = abs(c2) <= 1;
q2c = ELBOW*acos(min(max(c2, -1), 1));                      % elbow, 0 = straight [rad]
q1c = atan2(dy, dx) - atan2(L2*sin(q2c), L1 + L2*cos(q2c)); % absolute arm-1 angle [rad]
q1c = wrapdeg(q1c/d);  q2c = q2c/d;
ok = ok & q1c >= Q1_LIM(1) & q1c <= Q1_LIM(2) & q2c >= Q2_LIM(1) & q2c <= Q2_LIM(2);
x = gx(ok); y = gy(ok); q1c = q1c(ok); q2c = q2c(ok);
if isempty(x), error('No grid point is reachable - check L1, L2 and the joint limits.'); end

% Serpentine order (short moves), reversed on every other Z level
[~, ~, iy] = unique(round(y*1e6));
[~, o] = sortrows([iy, x.*(1 - 2*mod(iy,2))]);
nXY = numel(o); nZ = numel(Z_UP_MM);
PT = zeros(nXY*nZ, 5);                                       % x, y, z_up, q1_cad, q2_cad
for k = 1:nZ
    oo = o; if mod(k,2) == 0, oo = flipud(o); end
    PT((k-1)*nXY + (1:nXY), :) = [x(oo) y(oo) repmat(Z_UP_MM(k)*1e-3, nXY, 1) q1c(oo) q2c(oo)];
end
nP = size(PT,1);
% Simulation joint coordinates (no wrapping, so each joint moves the physical way)
q1s = S_1*(PT(:,4) - Q1_0);  q2s = S_2*(PT(:,5) - Q2_0);  zs = S_Z*PT(:,3);
fprintf('Workspace: %d reachable x-y points x %d Z levels = %d points (%d grid points skipped).\n', ...
    nXY, nZ, nP, numel(gx) - nXY);

%% 2) Find and import the XML ---------------------------------------------
if isempty(XML_FILE) || ~isfile(XML_FILE)
    xf = [dir(fullfile(here,'*.xml')); dir(fullfile(here,'*','*.xml'))];
    if isempty(xf), error('No .xml found in %s or its subfolders.', here); end
    if numel(xf) > 1
        fprintf('Several .xml files found:\n'); fprintf('  %s\n', xf.name);
        error('Set XML_FILE at the top of the script.');
    end
    cd(xf(1).folder); XML_FILE = xf(1).name;
end
fprintf('Importing %s ...\n', fullfile(pwd, XML_FILE));
if bdIsLoaded(MDL), close_system(MDL, 0); end
if isfile([MDL '.slx']), delete([MDL '.slx']); end
try
    smimport(XML_FILE, 'ModelName', MDL);
catch
    hm = smimport(XML_FILE); save_system(hm, MDL);
end
load_system(MDL);
set_param(MDL, 'SimMechanicsOpenEditorOnUpdate', 'off');
mc = find_system(MDL, 'LookUnderMasks','all', 'FollowLinks','on', ...
    'RegExp','on', 'ReferenceBlock','Mechanism Configuration$');
try, set_param(mc{1}, 'GravityVector', mat2str(GRAVITY)); catch
    warning('Set gravity manually in the Mechanism Configuration block.'); end

%% 3) Find and map the joints ---------------------------------------------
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

%% 4) Path through all points ---------------------------------------------
if strcmpi(MODE, 'identify')
    set_param(MDL, 'SimMechanicsOpenEditorOnUpdate', 'on');
    amp = [30*d -0.015 30*d 60*d]; WP = zeros(9,4);
    for a = 1:4, WP(2*a,a) = amp(a); end
    [t, q] = make_path(WP, VMAX/3, AMAX/10, 0.5, 0.4, DT);
else
    WP = [0 0 0 0; q1s*d, zs, q2s*d, repmat(J3_SIM_DEG*d, nP, 1)];   % start at the exported pose
    [t, q, tEnd] = make_path(WP, VMAX, AMAX, TMIN, DWELL, DT);
end
for a = 1:4, assignin('base', ['traj_' TAG{a}], [t q(:,a)]); end

%% 5) Rig joints, fix geometry, simulate ----------------------------------
for a = 1:4, rig_joint(J{a}, a == 2, TAG{a}); end
fix_geometry(MDL, {pwd, here, fileparts(here)}, PLACEHOLDER_GEOMETRY);
set_param(MDL, 'StopTime', num2str(t(end)), 'MaxStep', num2str(MAX_STEP), 'ReturnWorkspaceOutputs', 'on');
save_system(MDL);
fprintf('\nSimulating %.1f s ...\n', t(end));
out = sim(MDL);
if strcmpi(MODE, 'identify')
    fprintf('Identify run done: joints moved in the order J1, Z, J2, J3.\n'); return
end

% Static joint load at every point: median over the end of each dwell
tauG = zeros(nP,4); spread = zeros(1,4);
Tq = tEnd(:) - linspace(0, SAMPLE_WIN, 5);
for a = 1:4
    s = out.get(['tau_' TAG{a}]);
    [ts, iu] = unique(s.Time, 'last'); ys = squeeze(s.Data); ys = ys(iu);
    v = interp1(ts, ys, Tq, 'linear', 'extrap');
    tauG(:,a) = median(v, 2);
    spread(a) = max(max(v,[],2) - min(v,[],2));
end

%% 6) Checks ----------------------------------------------------------------
fprintf('\nStatic CAD load: Z force %.2f N (min %.2f / max %.2f; expect about -18.1)\n', ...
    mean(tauG(:,2)), min(tauG(:,2)), max(tauG(:,2)));
fprintf('Gravity torque about the vertical axes (max |tau|): J1 %.4f, J2 %.4f, J3 %.5f N*m\n', ...
    max(abs(tauG(:,[1 3 4]))));
if any(spread > 5e-3)                       % N*m or N; 5e-3 N*m at J1 is 0.25 mN*m at the motor
    warning('Torque still changing at the end of the dwell (spread %s) - increase DWELL.', mat2str(spread, 3));
end
if nZ > 1
    dz = 0;
    for a = 1:4
        A = reshape(tauG(:,a), nXY, nZ);
        for k = 2:2:nZ, A(:,k) = flipud(A(:,k)); end
        dz = max(dz, max(max(A,[],2) - min(A,[],2)));
    end
    fprintf('Largest change between Z levels at the same x-y point: %.2e (expect about 0)\n', dz);
end

%% 7) Motor static torque, per friction case -------------------------------
Kt  = T_HOLD ./ (sqrt(2)*I_RATED);          % N*m per A (phase peak)
Tav = Kt .* sqrt(2) .* I_RUN;               % available at standstill (no back-EMF) [N*m]
nC  = numel(CASES);
lev = [hypot(PT(:,1)-J1XY(1), PT(:,2)-J1XY(2)) + TOOL_LEN, zeros(nP,1), ...
       repmat(L2 + TOOL_LEN, nP, 1), repmat(TOOL_LEN, nP, 1)];     % worst-case lever arms [m]
TCJ  = [TC_J1; zeros(1,nC); TC_J2; TC_J3];
Need = zeros(nP,4,nC); Marg = zeros(nP,4,nC); comp = zeros(4,4,nC);  % comp: gravity, tip, friction, detent
res  = cell(4*nC, 11); r = 0;
for c = 1:nC
    for a = 1:4
        if a == 2
            k  = LEAD/(2*pi*ETA_Z(c));                 % lifting (worst direction)
            g  = abs(tauG(:,2))*k;  tp = F_TIP_V*k*ones(nP,1);  fr = FC_Z(c)*k + TC_MOT(c);
        else
            k  = 1/(N_GEAR(a)*ETA_BELT(c));
            g  = abs(tauG(:,a))*k;  tp = F_TIP_H*lev(:,a)*k;   fr = TCJ(a,c)*k + TC_MOT(c);
        end
        Need(:,a,c) = g + tp + fr + T_DETENT(a);
        Marg(:,a,c) = Tav(a) ./ Need(:,a,c);
        [pk, i] = max(Need(:,a,c));
        comp(:,a,c) = [g(i); tp(i); fr; T_DETENT(a)];
        r = r + 1;
        res(r,:) = {CASES{c}, TAG{a}, 1e3*pk, 1e3*PT(i,1), 1e3*PT(i,2), 1e3*PT(i,3), ...
            1e3*Tav(a), Tav(a)/pk, pk*I_RATED(a)/T_HOLD(a), I_RUN(a), Tav(a)/pk >= MARGIN_REQ};
    end
end

%% 8) Report ---------------------------------------------------------------
S = cell2table(res, 'VariableNames', {'Case','Axis','PeakNeed_mNm','x_mm','y_mm','zUp_mm', ...
    'Tavail_mNm','MinMargin','Irms_required_A','IRUN_A','Pass'});
fprintf('\nPeak STATIC motor torque over the workspace (gravity + tip force + breakaway friction + detent)\n');
fprintf('%-8s %-3s %10s %-22s %9s %8s %9s %6s %s\n', 'Case','Ax','Need[mNm]','   at x, y, zUp [mm]', ...
    'Avail[mNm]','Margin','Ireq[A]','IRUN','');
for k = 1:height(S)
    fl = 'OK'; if ~S.Pass(k), fl = sprintf('<-- below %.1fx', MARGIN_REQ); end
    if strcmp(S.Axis{k}, 'Z'), loc = '  (same at all points)';   % Z load does not depend on the pose
    else, loc = sprintf('%8.0f,%5.0f,%5.0f', S.x_mm(k), S.y_mm(k), S.zUp_mm(k)); end
    fprintf('%-8s %-3s %10.1f %-22s %9.0f %7.1fx %9.3f %6.2f  %s\n', S.Case{k}, S.Axis{k}, ...
        S.PeakNeed_mNm(k), loc, S.Tavail_mNm(k), S.MinMargin(k), S.Irms_required_A(k), S.IRUN_A(k), fl);
    if mod(k,4) == 0, fprintf('\n'); end
end
fprintf('Breakdown at the worst point, %s case [mN*m, motor side]:\n', CASES{nC});
fprintf('  %-3s %8s %8s %9s %7s\n', 'Ax','gravity','tip','friction','detent');
for a = 1:4, fprintf('  %-3s %8.1f %8.1f %9.1f %7.1f\n', TAG{a}, 1e3*comp(:,a,nC)); end
fprintf(['Notes: all loads added in the worst direction. Holding uses IRUN, not IHOLD.\n' ...
         '       J3 motor values, friction, tip forces and joint limits are ASSUMED.\n' ...
         '       Z leadscrew (8 mm lead) is NOT self-locking: keep drivers enabled.\n']);

% Per-point table
Tbl = table((1:nP)', 1e3*PT(:,1), 1e3*PT(:,2), 1e3*PT(:,3), PT(:,4), PT(:,5), q1s, q2s, 1e3*zs, ...
    tauG(:,1), tauG(:,2), tauG(:,3), tauG(:,4), 1e3*lev(:,1), 1e3*lev(:,3), 1e3*lev(:,4), ...
    'VariableNames', {'Point','x_mm','y_mm','zUp_mm','q1_cad_deg','q2_cad_deg','q1_sim_deg', ...
    'q2_sim_deg','z_sim_mm','tauG_J1_Nm','FG_Z_N','tauG_J2_Nm','tauG_J3_Nm', ...
    'lever_J1_mm','lever_J2_mm','lever_J3_mm'});
for c = 1:nC
    for a = 1:4, Tbl.(sprintf('Need_%s_%s_mNm', TAG{a}, CASES{c})) = 1e3*Need(:,a,c); end
    Tbl.(sprintf('MinMargin_%s', CASES{c})) = min(Marg(:,:,c), [], 2);
end

%% 9) Plots and files -------------------------------------------------------
sel = abs(PT(:,3) - Z_UP_MM(1)*1e-3) < 1e-9;
X = 1e3*PT(sel,1); Y = 1e3*PT(sel,2); MS = 45;
fig1 = figure('Name','SCARA4 static torque over the workspace','Color','w','Position',[60 60 1100 850]);
try, theme(fig1, 'light'); catch, end
for a = 1:4
    subplot(2,2,a); scatter(X, Y, MS, 1e3*Need(sel,a,nC), 's', 'filled'); hold on;
    plot(1e3*J1XY(1), 1e3*J1XY(2), 'k+', 'MarkerSize', 12, 'LineWidth', 2);
    axis equal; grid on; cb = colorbar; cb.Label.String = 'mN\cdotm';
    title(sprintf('%s motor static torque (%s friction)', TAG{a}, CASES{nC}));
    xlabel('x [mm]'); ylabel('y [mm]');
end
sgtitle(sprintf('Static motor torque, Z up %g mm, F_{tip} H/V = %.1f/%.1f N (+ = J1 axis)', ...
    Z_UP_MM(1), F_TIP_H, F_TIP_V));

fig2 = figure('Name','SCARA4 static margins','Color','w','Position',[90 90 1200 500]);
try, theme(fig2, 'light'); catch, end
subplot(1,2,1);
[mm, ax] = min(Marg(sel,:,nC), [], 2);
scatter(X, Y, MS, mm, 's', 'filled'); hold on;
plot(1e3*J1XY(1), 1e3*J1XY(2), 'k+', 'MarkerSize', 12, 'LineWidth', 2);
bad = mm < MARGIN_REQ;
if any(bad), plot(X(bad), Y(bad), 'rx', 'MarkerSize', 8, 'LineWidth', 1.5); end
axis equal; grid on; cb = colorbar; cb.Label.String = 'margin [x]';
title(sprintf('Worst-axis static margin (%s), %d points below %.0fx', CASES{nC}, nnz(bad), MARGIN_REQ));
xlabel('x [mm]'); ylabel('y [mm]');
fprintf('Axis that sets the worst margin (%s case, Z level 1): J1 %d, Z %d, J2 %d, J3 %d points\n', ...
    CASES{nC}, histcounts(ax, 0.5:1:4.5));
subplot(1,2,2);
bar(1e3*squeeze(max(Need,[],1))); hold on; grid on;
plot(1:4, 1e3*Tav, 'o', 'MarkerSize', 9, 'LineWidth', 2, 'Color', [1 0.55 0]);
plot(1:4, 1e3*Tav/MARGIN_REQ, 'v', 'MarkerSize', 8, 'LineWidth', 1.5, 'Color', [1 0.55 0]);
set(gca, 'XTickLabel', TAG); ylabel('mN\cdotm');
legend([CASES, {'available (IRUN)', sprintf('available / %.0f', MARGIN_REQ)}], 'Location', 'northwest');
title('Peak static motor torque over the workspace');

saveas(fig1, 'SCARA4_static_torque.png');
saveas(fig2, 'SCARA4_static_torque_margin.png');
writetable(Tbl, 'SCARA4_static_torque.csv');
save('SCARA4_static_torque.mat', 'Tbl', 'S', 'PT', 'tauG', 'Need', 'Marg', 'Tav', 'CASES', 'TAG');
fprintf('Saved SCARA4_static_torque.png / _margin.png / .csv / .mat\n');

%% ======================= LOCAL FUNCTIONS =======================
function a = wrapdeg(a), a = mod(a + 180, 360) - 180; end

function [t, q, tEnd] = make_path(WP, VMAX, AMAX, TMIN, DWELL, dt)
% Quintic moves between the rows of WP, with a dwell after each.
% tEnd(k) = time at the end of the dwell at WP(k+1,:).
nd = max(1, round(DWELL/dt)); nW = size(WP,1);
Qc = cell(2*nW-1, 1); tEnd = zeros(nW-1, 1);
Qc{1} = repmat(WP(1,:), nd, 1); n = nd;
for k = 1:nW-1
    D = WP(k+1,:) - WP(k,:);
    T = max([abs(D)*1.875./VMAX, sqrt(abs(D)*5.7735./AMAX), TMIN]);
    m = ceil(T/dt); s = (1:m)'/m;
    Qc{2*k}   = WP(k,:) + (10*s.^3 - 15*s.^4 + 6*s.^5)*D;
    Qc{2*k+1} = repmat(WP(k+1,:), nd, 1);
    n = n + m + nd; tEnd(k) = (n-1)*dt;
end
q = vertcat(Qc{:}); t = (0:size(q,1)-1)'*dt;
end

% ---- Functions below are copied unchanged from SCARA4_friction_margins.m ----
function n = getn(b), n = get_param(b, 'Name'); end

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
