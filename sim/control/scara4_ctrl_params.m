function P = scara4_ctrl_params()
%SCARA4_CTRL_PARAMS  All tunable parameters for SCARA4_control_sim.m
%
% Axis order everywhere: [J1, Z, J2, J3]
% Joint units: J1/J2/J3 in rad, Z in m (positive = UP).
% Joint zero = the exported SolidWorks pose (q1 = +88.295 deg, q2 = -95.622 deg).
% Simscape sign factors if you need to map to the CAD model: s_z = -1, s_2 = -1.
%
% Hardware modelled:
%   MAX32690 EV kit  -> control loop at F_CTRL, step generator ISR at 1/DT_SIM
%   TMC2209 SilentStepStick (UART addr 0-3, 1/16 microstep, IRUN / IHOLD)
%   17HS4401 NEMA17 on J1, Z, J2; pancake NEMA17 on J3 (values ASSUMED)
%   MT6701 14-bit magnetic encoder on each motor shaft, read over SSI
%
% Everything marked ASSUMED should be replaced by measured values.

d = pi/180;

%% ---------------- Simulation ----------------
P.DT_SIM   = 25e-6;      % plant step = step-generator ISR period [s] (40 kHz)
P.F_CTRL   = 1000;       % control loop rate [Hz]
P.SEED     = 1;          % random seed (encoder noise)
P.COMPARE_OPEN_LOOP = true;   % also run plain open-loop stepping for comparison

%% ---------------- Controller gains (tune these) ----------------
% Velocity command at the motor:  w = N*qd_ref + KP*e + KI*int(e)
% e = motor-side position error from the encoder [rad].
% KP in 1/s, KI in 1/s^2. KI = KP^2/4 gives a critically damped loop
% (bandwidth about KP/(2*pi) Hz). Keep KP/(2*pi) well below the stepper
% resonance (about 34 Hz on J1) and below F_CTRL/20.
P.KP = [30  60  40  80];
P.KI = P.KP.^2/4;
P.LEAD_MAX_FS = 0.8;     % max field lead over rotor [full steps] (stall prevention, < 1.0)
P.VEL_FILT    = 0.3;     % encoder velocity filter coefficient (0-1, 1 = no filtering)

%% ---------------- Trajectory planner ----------------
% Waypoints relative to the exported pose [J1 rad, Z m, J2 rad, J3 rad].
% Includes direction reversals so backlash shows up.
P.WAYPOINTS = [  0      0      0      0
                60*d   0.020  60*d   90*d
               -30*d   0.005 -30*d  -45*d
                 0      0      0      0 ];
P.DWELL  = 0.4;          % pause at each waypoint [s]
P.FINAL_HOLD = 1.5;      % hold at the end (disturbance test happens here) [s]
P.VMAX   = [1.5 0.03 2 4];      % rad/s, m/s
P.AMAX   = [8   0.4  10 20];    % rad/s^2, m/s^2

%% ---------------- Disturbance (collision) test ----------------
P.DIST_ON   = true;
P.DIST_AXIS = 1;         % 1=J1, 2=Z, 3=J2, 4=J3
P.DIST_MAG  = 6.0;       % joint torque [N*m] (force in N for Z). 6 N*m at J1 forces slipping
P.DIST_T_FROM_END = 1.2; % starts this many seconds before the end
P.DIST_DUR  = 0.1;       % [s]

%% ---------------- Drive train ----------------
P.LEAD   = 8e-3;                       % T8, 2 mm pitch x 4 starts (confirmed)
P.N      = [20  2*pi/P.LEAD  16  4.5]; % motor rad per joint unit
P.ETA    = [0.95 0.66 0.95 0.95];      % belt / leadscrew efficiency (typical)

%% ---------------- Load (from the CAD export) ----------------
P.Q0     = [88.295*d 0 -95.622*d 0];   % exported pose (geometric angles)
P.L1 = 0.228;  P.L2 = 0.1365;          % link lengths [m]
P.J1_INERTIA_AB = [0.0730 0.0270];     % J1 inertia = a + b*cos(q2_geom) [kg*m^2] (fit to CAD sim)
P.J_LOAD = [NaN 1.842 0.01047 0.00025];% Z mass [kg]; J2, J3 inertia [kg*m^2]
P.M_Z    = 1.842;  P.G = 9.80665;

%% ---------------- Motors (17HS4401; J3 ASSUMED) ----------------
P.T_HOLD  = [0.40 0.40 0.40 0.13];     % holding torque [N*m] (2 phases at I_RATED)
P.I_RATED = [1.7  1.7  1.7  1.0];      % [A rms]
P.R_PH    = [1.5  1.5  1.5  2.4];      % [ohm]
P.L_PH    = [2.8  2.8  2.8  3.0]*1e-3; % [H]
P.J_ROTOR = [54   54   54   54]*1e-7;  % [kg*m^2]
P.T_DETENT= [0.022 0.022 0.022 0.015]; % [N*m]
P.D_MOT   = [5e-3 5e-3 5e-3 5e-3];     % rotor damping vs field [N*m*s/rad] ASSUMED
P.ROTOR_TEETH = 50;
P.V_SUPPLY = 24;                       % [V] ASSUMED

%% ---------------- TMC2209 settings ----------------
P.USTEP   = 16;   P.FULLSTEPS = 200;
P.I_RUN   = [1.0  1.0  1.0  0.7];      % IRUN [A rms]
P.I_HOLD  = [0.5  0.6  0.5  0.35];     % IHOLD [A rms] (Z: keep >= 0.4 A, not self-locking)
P.HOLD_DELAY = 0.5;                    % no steps for this long -> IHOLD [s] (standstill + TPOWERDOWN)
P.F_STEP_MAX = 25e3;                   % max STEP rate [Hz]

%% ---------------- Encoder (MT6701, SSI) ----------------
P.ENC_BITS  = 14;
P.ENC_NOISE_LSB = 0.5;                 % RMS noise [LSB] ASSUMED

%% ---------------- Friction (typical case, ASSUMED) ----------------
P.TC_J   = [0.15 5    0.06  0.015];    % joint Coulomb [N*m] (Z: N)
P.B_J    = [0.005 10  0.005 0.0005];   % joint viscous [N*m*s/rad] (Z: N*s/m)
P.TC_MOT = [0.005 0.005 0.005 0.005];  % motor bearing friction [N*m]
P.V_SMOOTH = [0.01 5e-4 0.01 0.01];    % tanh smoothing speed (rad/s, m/s)

%% ---------------- Backlash and transmission stiffness (ASSUMED) ----------------
P.BACKLASH = [0.15*d 0.05e-3 0.15*d 0.30*d];  % total play at the joint (Z: m)
P.K_TRANS  = [2000 5e6 800 50];               % belt / screw stiffness at joint [N*m/rad] (Z: N/m)
P.ZETA_TRANS = 0.1;                           % damping ratio of the transmission mode
end
