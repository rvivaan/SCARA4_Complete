function F = scara4_foc_params(axisIdx, over)
%SCARA4_FOC_PARAMS  Parameters of the single-axis FOC loop model (SCARA4_foc_loop.slx).
%
%   F = scara4_foc_params(axisIdx, over)   axisIdx: 1=J1, 2=Z, 3=J2, 4=J3 (default 1)
%   over: optional struct overriding the FOC design choices below, e.g.
%         struct('BW_SPD', 40, 'TH_OFF', 0.1, 'DECOUPLE', 0)
%
% All plant / drive-train / motor / encoder / trajectory values come from
% scara4_ctrl_params.m (same numbers as SCARA4_control_sim.m). Only the
% FOC-specific design choices below are new. They are DESIGN CHOICES, not
% measurements, and are meant to be tuned:
%   F.F_CUR / F.F_SPD   inner-loop rates (current loop, speed loop)
%   F.BW_CUR / F.BW_SPD current / speed loop bandwidths [Hz]
%   F.VMAX_DRIVE        voltage vector limit (two H-bridges, ASSUMED = V_SUPPLY)
%   F.TH_OFF            electrical-zero alignment error [rad] (0 = perfectly aligned)
%
% Joint units: J1/J2/J3 in rad, Z in m (positive = up), as in scara4_ctrl_params.
% The motor model is an ideal two-phase machine in the alpha/beta frame:
%   torque = Kt*(-i_a*sin(th_e) + i_b*cos(th_e)),  Kt = T_HOLD/(sqrt(2)*I_RATED)
% (same Kt as SCARA4_control_sim.m). Motor values for J3 are ASSUMED.

if nargin < 1, axisIdx = 1; end
if nargin < 2, over = struct(); end
a = axisIdx;
P = scara4_ctrl_params();
F.P = P;  F.axis = a;
F.axisName = {'J1','Z','J2','J3'}; F.axisName = F.axisName{a};

%% ---------------- FOC design choices (tunable) ----------------
F.F_CUR  = 20e3;        % current loop rate [Hz]
F.F_SPD  = 5e3;         % speed loop rate [Hz]
F.BW_CUR = 800;         % current loop bandwidth [Hz]
% F.BW_SPD (speed loop bandwidth) is derived below from the transmission anti-resonance;
% override with struct('BW_SPD', hz).
F.NOTCH_ON = 1;         % 1 = notch filter on the iq command at the motor-side resonance
F.NOTCH_SCALE = 0.9;    % notch centre = NOTCH_SCALE * resonance (backlash lowers the effective resonance)
F.NOTCH_ZZ = 0.15;      % notch zero damping (depth = ZZ/ZP)
F.NOTCH_ZP = 1.0;       % notch pole damping (width)
F.VEL_WIN = 1e-3;       % encoder velocity: difference over this window [s]
F.VEL_FILT = 0.3;      % speed estimate low-pass coefficient (0-1)
F.VMAX_DRIVE = P.V_SUPPLY;   % [V] vector limit, two H-bridges (ASSUMED)
F.TH_OFF = 0;           % electrical alignment error [rad]
F.DECOUPLE = 1;         % 1 = d/q decoupling + back-EMF feed-forward
F.IQ_LIMIT = sqrt(2)*P.I_RUN(a);   % iq amplitude limit [A] (IRUN is an rms value)
F.W_SPAN = 1.5;         % motor speed command limit = W_SPAN*N*VMAX
F.NOISE_ON = 1;         % 1 = encoder noise on
F.LOG_TS = 5e-4;        % logging period [s]
of = fieldnames(over);  for i = 1:numel(of), F.(of{i}) = over.(of{i}); end

%% ---------------- Simulation timing ----------------
F.DT = P.DT_SIM;                       % fixed solver step [s] (40 kHz)
F.Tcur = 1/F.F_CUR;  F.Tspd = 1/F.F_SPD;  F.Tpos = 1/P.F_CTRL;

%% ---------------- Axis data ----------------
N = P.N(a);  NR = P.ROTOR_TEETH;
Kt = P.T_HOLD(a)/(sqrt(2)*P.I_RATED(a));
R = P.R_PH(a);  L = P.L_PH(a);  JR = P.J_ROTOR(a);
KB = P.K_TRANS(a);  HB = P.BACKLASH(a)/2;
JL = P.J_LOAD(a);
if a == 1
    JL = P.J1_INERTIA_AB(1) + P.J1_INERTIA_AB(2)*cos(P.Q0(3));   % J2 held at the exported pose
    JLdesign = sum(P.J1_INERTIA_AB);                              % worst case for gain design
else
    JLdesign = JL;
end
Jeq = JL*JR*N^2/(JL + JR*N^2);
CB  = 2*P.ZETA_TRANS*sqrt(KB*Jeq);
FG  = 0;  if a == 2, FG = -P.M_Z*P.G; end          % gravity on Z [N]
F.N = N; F.Kt = Kt; F.NR = NR;

% plant parameter vector (order used by the PlantDyn block)
F.pl = [R L Kt NR JR N KB CB HB P.ETA(a) P.TC_J(a) P.B_J(a) P.V_SMOOTH(a) ...
        JL P.TC_MOT(a) P.T_DETENT(a) FG];

%% ---------------- Encoder ----------------
F.LSB = 2*pi/2^P.ENC_BITS;
F.enc_sigma = F.NOISE_ON*P.ENC_NOISE_LSB*F.LSB;     % rad RMS
F.enc_var = F.enc_sigma^2 + eps;                    % Random Number block variance (>0)

%% ---------------- Controller gains ----------------
Jtot = JR + JLdesign/N^2;                           % total inertia at the motor [kg*m^2]
wcur = 2*pi*F.BW_CUR;
% The motor encoder sits before the belt/leadscrew compliance. With only the motor
% inertia visible above the anti-resonance sqrt(KB/JL), the speed loop must stay below it:
Km = KB/N^2;  JLm = JLdesign/N^2;
w_ar = sqrt(KB/JLdesign);                       % anti-resonance [rad/s] (joint side)
w_res = sqrt(Km*(1/JR + 1/JLm));                % motor-side resonance [rad/s]
F.w_antires = w_ar;  F.w_res = w_res;
if isfield(over, 'BW_SPD')
    wspd = 2*pi*over.BW_SPD;
else
    wspd = min(max(4*P.KP(a), 2*pi*10), w_ar/3);
end
F.BW_SPD = wspd/(2*pi);
% notch at the resonance (bilinear, pre-warped): zeros damping 0.05, poles damping 0.5
zz = F.NOTCH_ZZ;  zp = F.NOTCH_ZP;  Ts_s = F.Tspd;  cc = 2/Ts_s;  wd = cc*tan(F.NOTCH_SCALE*w_res*Ts_s/2);
if F.NOTCH_ON
    nb = [cc^2 + 2*zz*wd*cc + wd^2, 2*(wd^2 - cc^2), cc^2 - 2*zz*wd*cc + wd^2];
    na = [cc^2 + 2*zp*wd*cc + wd^2, 2*(wd^2 - cc^2), cc^2 - 2*zp*wd*cc + wd^2];
    nb = nb/na(1);  na = na/na(1);
else
    nb = [1 0 0];  na = [1 0 0];
end
Kpi = wcur*L;  Kii = wcur*R;                        % pole-zero cancellation PI
Kpw = wspd*Jtot/Kt;  Kiw = Kpw*wspd/4;              % speed PI (critically damped zero)
Wmax = F.W_SPAN*N*P.VMAX(a);
Wint = 0.5*Wmax;                                    % position-integral contribution clamp [rad/s]

% initial hold equilibrium (Z hangs on the screw, held by iq)
dz0 = 0;  if a == 2, dz0 = HB + P.M_Z*P.G/KB; end
thm0 = N*dz0;
iq0 = -FG/(N*Kt);
F.thm0 = thm0;  F.dz0 = dz0;  F.iq0 = iq0;
F.ia0 = -iq0*sin(NR*thm0);  F.ib0 = iq0*cos(NR*thm0);
F.enc0 = round(thm0/F.LSB)*F.LSB;                   % initial encoder reading [rad]

F.cpos = [P.KP(a) P.KI(a) F.Tpos Wmax Wint];
F.cspd = [Kpw Kiw F.Tspd F.VEL_FILT F.IQ_LIMIT iq0/Kiw max(1, min(30, round(F.VEL_WIN/F.Tspd))) nb(1) nb(2) nb(3) na(2) na(3)];
F.ccur = [Kpi Kii F.Tcur L NR Kt F.VMAX_DRIVE F.TH_OFF F.DECOUPLE];
F.gains = struct('Kpi', Kpi, 'Kii', Kii, 'Kpw', Kpw, 'Kiw', Kiw, 'Jtot', Jtot, 'Wmax', Wmax);

%% ---------------- Trajectory (same planner as the firmware) ----------------
CT.F_CTRL = P.F_CTRL;  CT.VMAX = P.VMAX;  CT.AMAX = P.AMAX;
tr = s4_make_traj(CT, P.WAYPOINTS, P.DWELL, P.FINAL_HOLD);
F.t_ref = tr.t;
F.q_ref = tr.q(:, a);  F.qd_ref = tr.qd(:, a);
F.base = F.enc0 - N*F.q_ref(1);                     % encoder offset at power-up
F.ref_pos = [F.t_ref, F.base + N*F.q_ref];          % motor-side position reference [rad]
F.ref_vel = [F.t_ref, N*F.qd_ref];                  % motor-side velocity reference [rad/s]
F.Tstop = F.t_ref(end);

%% ---------------- Disturbance (collision test) ----------------
F.dist_amp = P.DIST_ON*(P.DIST_AXIS == a)*P.DIST_MAG;
F.dist_t0  = F.Tstop - P.DIST_T_FROM_END;
F.dist_dur = P.DIST_DUR;
end
