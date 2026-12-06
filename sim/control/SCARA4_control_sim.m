%% SCARA4_control_sim.m
% Closed-loop control simulation for the SCARA4 arm axes J1, Z, J2, J3
% (end-effector motors are not included).
%
% Hardware: MAX32690 EV kit + TMC2209 SilentStepStick (STEP/DIR, UART config)
%           + MT6701 14-bit magnetic encoder on each motor shaft (SSI).
%
% Control architecture (per axis, identical structure, different gains):
%   1. Trajectory planner (quintic, synchronised)  -> q_ref, qd_ref
%   2. Encoder read (SSI, 14 bit) + multi-turn unwrap -> theta_enc
%   3. Position loop:  w = N*qd_ref + KP*e + KI*int(e),   e = N*q_ref - theta_enc
%   4. Lead limiter: keeps the commanded field within +/-LEAD_MAX_FS full steps of
%      the rotor, so the motor never stalls (field cannot run away from the rotor)
%   5. Step-rate clamp to F_STEP_MAX, integrator anti-windup
%   6. Step generator ISR (phase accumulator) -> STEP/DIR pulses to the TMC2209
%   7. TMC2209 current: IRUN while stepping, IHOLD after HOLD_DELAY of no steps
%
% Plant (per axis): stepper torque-angle curve with current and speed limits,
% detent torque, rotor inertia, belt/leadscrew stiffness with backlash,
% load inertia (J1 depends on q2), friction, Z gravity, leadscrew efficiency,
% and an optional collision torque.
%
% Pure MATLAB: no Simulink or toolboxes needed. All parameters are in
% scara4_ctrl_params.m. To try a change without editing that file:
%   P = scara4_ctrl_params(); P.KP(1) = 20;  then run this script with
%   USE_WORKSPACE_P = true.

if ~exist('USE_WORKSPACE_P', 'var') || ~USE_WORKSPACE_P
    clear; P = scara4_ctrl_params();
end
clear USE_WORKSPACE_P
close all; clc;
here = fileparts(mfilename('fullpath')); if isempty(here), here = pwd; end
repoRoot = fileparts(fileparts(here));
if exist('scara4_paths', 'file') ~= 2 && isfile(fullfile(repoRoot, 'setup_paths.m'))
    addpath(repoRoot); setup_paths();
end
paths = scara4_paths();
if ~isfolder(paths.resultsDir), mkdir(paths.resultsDir); end

TAG = {'J1','Z','J2','J3'};
SC  = [180/pi 1e3 180/pi 180/pi];     % report units: deg, mm, deg, deg
UNIT = {'deg','mm','deg','deg'};

fprintf('SCARA4 control simulation (MAX32690 + TMC2209 + MT6701)\n');
fprintf('KP = %s 1/s, KI = %s 1/s^2, lead limit = %.2f full steps\n', ...
    mat2str(P.KP), mat2str(round(P.KI)), P.LEAD_MAX_FS);

%% Trajectory at the control rate
Tc = 1/P.F_CTRL;
[qr, qdr] = make_traj(P.WAYPOINTS, P.VMAX, P.AMAX, P.DWELL, P.FINAL_HOLD, Tc);
nT = size(qr,1);  t = (0:nT-1)'*Tc;
fprintf('Trajectory: %.2f s, %d control ticks, %d plant steps per tick\n', ...
    t(end), nT, round(Tc/P.DT_SIM));

%% Run
modes = {'closed'};
if P.COMPARE_OPEN_LOOP, modes{end+1} = 'open'; end
R = struct();
for m = 1:numel(modes)
    fprintf('\nSimulating %s loop ... ', modes{m}); tic;
    R.(modes{m}) = simulate(P, qr, qdr, strcmp(modes{m}, 'closed'));
    fprintf('done in %.1f s\n', toc);
end

%% Report
kDist = nT + 1;
if P.DIST_ON, kDist = max(1, round((t(end) - P.DIST_T_FROM_END)/Tc)); end
for m = 1:numel(modes)
    L = R.(modes{m});
    err  = L.q - qr;                    % true joint error (load side)
    blind = L.qhat - L.q;               % what the motor encoder cannot see
    tipE = tip_err(P, L.q, qr);
    mv = (1:nT)' < kDist;
    fprintf('\n=== %s loop ===\n', upper(modes{m}));
    fprintf('%-3s %16s %14s %16s %14s %10s %7s %10s\n', 'Ax', 'max err (move)', ...
        'final err', 'enc-blind max', 'max lead [FS]', 'slips', 'STEP', 'I peak');
    for a = 1:4
        fprintf('%-3s %12.3f %-3s %10.3f %-3s %12.3f %-3s %12.2f %10d %6.1fk %8.2f A\n', TAG{a}, ...
            max(abs(err(mv,a)))*SC(a), UNIT{a}, err(end,a)*SC(a), UNIT{a}, ...
            max(abs(blind(:,a)))*SC(a), UNIT{a}, max(abs(L.lead(:,a))), ...
            L.slips(a), max(abs(L.f(:,a)))/1e3, max(L.I(:,a)));
    end
    fprintf('Tool-tip XY error: max during motion %.3f mm, final %.3f mm\n', ...
        max(tipE(mv))*1e3, tipE(end)*1e3);
end
fprintf(['\nNotes: "enc-blind" = backlash + belt stretch between motor encoder and joint;\n' ...
         'a motor-side encoder cannot correct it. Slips = electrical periods (4 full steps)\n' ...
         'the rotor was pushed through. Friction, backlash, stiffness, J3 motor: ASSUMED.\n']);

%% Plots
col = struct('closed', [0.1 0.4 0.8], 'open', [0.85 0.2 0.1]);
f1 = figure('Name','SCARA4 control: tracking','Color','w','Position',[60 60 1200 800]);
try, theme(f1,'light'); catch, end
for a = 1:4
    subplot(4,2,2*a-1); hold on; grid on;
    for m = 1:numel(modes)
        plot(t, (R.(modes{m}).q(:,a) - qr(:,a))*SC(a), 'Color', col.(modes{m}), 'LineWidth', 1);
    end
    ylabel(UNIT{a}); title([TAG{a} ' joint error (true load)']);
    if P.DIST_ON && kDist <= nT, xline(t(kDist), ':', 'collision'); end
    if a == 1, legend(modes, 'Location', 'best'); end
    subplot(4,2,2*a); hold on; grid on;
    plot(t, R.closed.lead(:,a), 'Color', col.closed, 'LineWidth', 1);
    yline( P.LEAD_MAX_FS, '--', 'Color', [1 0.55 0]); yline(-P.LEAD_MAX_FS, '--', 'Color', [1 0.55 0]);
    ylabel('full steps'); title([TAG{a} ' field lead over rotor (closed loop)']);
end
xlabel(subplot(4,2,7), 't [s]'); xlabel(subplot(4,2,8), 't [s]');
saveas(f1, fullfile(paths.resultsDir, 'SCARA4_control_tracking.png'));

f2 = figure('Name','SCARA4 control: drive signals','Color','w','Position',[90 90 1200 700]);
try, theme(f2,'light'); catch, end
for a = 1:4
    subplot(4,2,2*a-1); hold on; grid on;
    plot(t, R.closed.f(:,a)/1e3, 'Color', col.closed);
    yline(P.F_STEP_MAX/1e3, '--', 'Color', [1 0.55 0]); yline(-P.F_STEP_MAX/1e3, '--', 'Color', [1 0.55 0]);
    ylabel('kHz'); title([TAG{a} ' STEP rate']);
    subplot(4,2,2*a); hold on; grid on;
    plot(t, R.closed.I(:,a), 'Color', col.closed, 'LineWidth', 1.2);
    ylabel('A rms'); title([TAG{a} ' TMC2209 current setting']); ylim([0 1.2*max(P.I_RUN)]);
end
xlabel(subplot(4,2,7), 't [s]'); xlabel(subplot(4,2,8), 't [s]');
saveas(f2, fullfile(paths.resultsDir, 'SCARA4_control_drive.png'));

save(fullfile(paths.resultsDir, 'SCARA4_control_results.mat'), 'P', 'R', 't', 'qr', 'qdr');
fprintf('Saved SCARA4_control_tracking.png, SCARA4_control_drive.png, SCARA4_control_results.mat in %s\n', paths.resultsDir);

%% ======================= LOCAL FUNCTIONS =======================
function L = simulate(P, qr, qdr, closed)
% Firmware-equivalent controller at F_CTRL + plant integrated at DT_SIM.
rng(P.SEED);
Tc = 1/P.F_CTRL;  DT = P.DT_SIM;  nsub = round(Tc/DT);  nT = size(qr,1);
N = P.N;  NR = P.ROTOR_TEETH;  Pe = 2*pi/NR;           % electrical period [rad]
DSTEP = 2*pi/(P.FULLSTEPS*P.USTEP);  FS = (pi/2)/NR;   % microstep, full step [rad]
LEADMAX = P.LEAD_MAX_FS*FS;
Kt = P.T_HOLD ./ (sqrt(2)*P.I_RATED);
LSB = 2*pi/2^P.ENC_BITS;  HALF = 2^(P.ENC_BITS-1);  FULL = 2^P.ENC_BITS;
JR = P.J_ROTOR;  KB = P.K_TRANS;  HB = P.BACKLASH/2;
g_force = [0 -P.M_Z*P.G 0 0];

JL = P.J_LOAD;  JL(1) = P.J1_INERTIA_AB(1) + P.J1_INERTIA_AB(2)*cos(P.Q0(3));
Jeq = JL.*JR.*N.^2 ./ (JL + JR.*N.^2);
CB  = 2*P.ZETA_TRANS*sqrt(KB.*Jeq);

% ---- initial equilibrium (Z hanging on the screw, held at IHOLD)
q = zeros(1,4); qd = zeros(1,4); wm = zeros(1,4);
dz0 = [0, HB(2) + P.M_Z*P.G/KB(2), 0, 0];
thm = N.*(q + dz0);
treq = [0, P.M_Z*P.G/N(2), 0, 0];
thf0 = thm + asin(min(treq./(Kt*sqrt(2).*P.I_HOLD), 1))/NR;
p = zeros(1,4); acc = zeros(1,4);

% ---- controller state (this block maps 1:1 to the firmware)
raw = floor(mod(thm, 2*pi)/LSB);
cnt = raw;  rprev = raw;
off = round((thm - raw*LSB)/(2*pi))*2*pi;      % multi-turn offset from homing
th_enc = off + cnt*LSB;
th_sync = th_enc;  p_sync = p;                 % field assumed at rotor after enable
base = th_enc - N.*qr(1,:);
integ = zeros(1,4); west = zeros(1,4); tstill = 1e3*ones(1,4);
kslip = zeros(1,4); slips = zeros(1,4); f = zeros(1,4);

L.q = zeros(nT,4); L.qhat = L.q; L.lead = L.q; L.f = L.q; L.I = L.q;
tEnd = (nT-1)*Tc;  tD0 = tEnd - P.DIST_T_FROM_END;

for k = 1:nT
    tk = (k-1)*Tc;
    % ===== CONTROLLER (runs once per control tick) =====
    r = floor(mod(thm + P.ENC_NOISE_LSB*LSB*randn(1,4), 2*pi)/LSB);   % SSI read
    dd = r - rprev;  dd = mod(dd + HALF, FULL) - HALF;  cnt = cnt + dd;  rprev = r;
    th_old = th_enc;  th_enc = off + cnt*LSB;
    west = (1-P.VEL_FILT)*west + P.VEL_FILT*(th_enc - th_old)/Tc;
    thf_est = th_sync + (p - p_sync)*DSTEP;          % field angle from steps issued
    lead_now = thf_est - th_enc;
    big = abs(lead_now/Pe - kslip) > 0.75;           % rotor slipped an electrical period
    kn = round(lead_now/Pe);
    slips = slips + big.*abs(kn - kslip);  kslip(big) = kn(big);

    e = base + N.*qr(k,:) - th_enc;
    if closed
        w = N.*qdr(k,:) + P.KP.*e + P.KI.*integ;
        th_pred = th_enc + west*Tc;
        f_end = thf_est + w*Tc;
        le = mod(f_end - th_pred + Pe/2, Pe) - Pe/2;  % lead at end of tick (wrapped)
        f_end = f_end - max(le - LEADMAX, 0) + max(-LEADMAX - le, 0);
        fr = (f_end - thf_est)/Tc/DSTEP;
        limited = abs(fr) > P.F_STEP_MAX | abs(le) > LEADMAX;
        fr = min(max(fr, -P.F_STEP_MAX), P.F_STEP_MAX);
        integ = integ + (~limited).*e*Tc;            % anti-windup
    else
        kn1 = min(k+1, nT);                          % plain open-loop stepping
        fr = (base + N.*qr(kn1,:) - thf_est)/Tc/DSTEP;
        fr = min(max(fr, -P.F_STEP_MAX), P.F_STEP_MAX);
    end
    f = fr;
    iset = P.I_RUN;  iset(tstill > P.HOLD_DELAY) = P.I_HOLD(tstill > P.HOLD_DELAY);

    L.q(k,:) = q;  L.qhat(k,:) = (th_enc - base)./N;
    L.lead(k,:) = (mod(lead_now + Pe/2, Pe) - Pe/2)/FS;
    L.f(k,:) = f;  L.I(k,:) = iset;

    % ===== PLANT (step ISR + mechanics at DT) =====
    stepped = false(1,4);
    distOn = P.DIST_ON && tk >= tD0 && tk < tD0 + P.DIST_DUR;
    for j = 1:nsub
        acc = acc + f*DT;
        st = (acc >= 1) - (acc <= -1);
        acc = acc - st;  p = p + st;  stepped = stepped | (st ~= 0);
        thf = thf0 + p*DSTEP;  wf = f*DSTEP;

        aw = abs(wm);  E = Kt.*aw;  we = NR*aw;       % current limit vs speed
        Aq = P.R_PH.^2 + (we.*P.L_PH).^2;  Bq = 2*P.R_PH.*E;  Cq = E.^2 - P.V_SUPPLY^2;
        Imax = max((-Bq + sqrt(max(Bq.^2 - 4*Aq.*Cq, 0)))./(2*Aq), 0);
        Tamp = Kt.*min(sqrt(2)*iset, Imax);
        tm = -Tamp.*sin(NR*(thm - thf)) - P.D_MOT.*(wm - wf) ...
             - P.T_DETENT.*sin(4*NR*thm) - P.TC_MOT.*tanh(wm/0.5);

        dl = thm./N - q;                              % transmission with backlash
        dz = (dl - HB).*(dl > HB) + (dl + HB).*(dl < -HB);
        tc = KB.*dz + CB.*(wm./N - qd).*(dz ~= 0);
        fac = P.ETA.^(-tanh(tc.*qd/0.01));            % 1/eta driving, eta back-driven

        JL(1) = P.J1_INERTIA_AB(1) + P.J1_INERTIA_AB(2)*cos(P.Q0(3) + q(3));
        fext = g_force;
        if distOn, fext(P.DIST_AXIS) = fext(P.DIST_AXIS) + P.DIST_MAG; end
        qdd = (tc - P.TC_J.*tanh(qd./P.V_SMOOTH) - P.B_J.*qd + fext)./JL;
        wmd = (tm - tc./N.*fac)./JR;
        wm = wm + wmd*DT;  qd = qd + qdd*DT;          % semi-implicit Euler
        thm = thm + wm*DT; q = q + qd*DT;
    end
    tstill(stepped) = 0;  tstill(~stepped) = tstill(~stepped) + Tc;
end
L.slips = slips;
end

function [q, qd] = make_traj(WP, VMAX, AMAX, DWELL, FINAL, dt)
nd = round(DWELL/dt);
q = repmat(WP(1,:), nd, 1);  qd = zeros(nd, 4);
for k = 1:size(WP,1)-1
    D = WP(k+1,:) - WP(k,:);
    T = max([abs(D)*1.875./VMAX, sqrt(abs(D)*5.7735./AMAX), 0.2]);
    n = ceil(T/dt);  T = n*dt;  s = (1:n)'*dt/T;
    pp = 10*s.^3 - 15*s.^4 + 6*s.^5;
    pd = (30*s.^2 - 60*s.^3 + 30*s.^4)/T;
    nh = nd;  if k == size(WP,1)-1, nh = round(FINAL/dt); end
    q  = [q;  WP(k,:) + pp*D;  repmat(WP(k+1,:), nh, 1)];   %#ok<AGROW>
    qd = [qd; pd*D;            zeros(nh, 4)];               %#ok<AGROW>
end
end

function e = tip_err(P, q, qr)
fk = @(Q) [P.L1*cos(P.Q0(1)+Q(:,1)) + P.L2*cos(P.Q0(1)+Q(:,1)+P.Q0(3)+Q(:,3)), ...
           P.L1*sin(P.Q0(1)+Q(:,1)) + P.L2*sin(P.Q0(1)+Q(:,1)+P.Q0(3)+Q(:,3))];
e = sqrt(sum((fk(q) - fk(qr)).^2, 2));
end
