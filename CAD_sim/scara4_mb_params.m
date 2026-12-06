function P = scara4_mb_params()
%SCARA4_MB_PARAMS  Tunable parameters for the Simscape Multibody control test
%   (SCARA4_ControlGUI / SCARA4_build_control_model / SCARA4StepperPlant).
%
% Axis order everywhere: [J1, Z, J2, J3]. End-effector motors not included.
% Inside the model all joint values are SIMSCAPE joint coordinates
% (rad, and m for Z; z_sim positive = DOWN). The GUI converts to/from
% "user" units: J1/J2/J3 in deg relative to home, Z in mm UP.
% Home = the exported SolidWorks pose (all Simscape joints = 0).
% Values marked ASSUMED should be replaced by measurements.

d = pi/180;

%% Timing (MAX32690 firmware equivalent)
P.F_CTRL   = 1000;     % control loop [Hz]
P.DT_BLOCK = 50e-6;    % sample time of the drive block in Simulink [s]
P.DT_ROTOR = 25e-6;    % internal rotor / step-generator step (40 kHz ISR) [s]
P.SEED     = 1;

%% Controller (tune)
P.KP = [30 60 40 80];          % [1/s]
P.KI = P.KP.^2/4;              % [1/s^2]  (KP^2/4 = critically damped)
P.LEAD_MAX_FS = 0.8;           % field lead limit [full steps]
P.VEL_FILT    = 0.3;           % encoder velocity filter (0..1)

%% Trajectory planner
P.VMAX = [1.5 0.03 2 4];       % rad/s, m/s
P.AMAX = [8   0.4  10 20];     % rad/s^2, m/s^2
P.DWELL = 0.4;                 % pause at each waypoint [s]
P.FINAL_HOLD = 1.5;            % hold after last waypoint [s]

%% Kinematics / conventions (from the CAD XML guide and the torque runs)
P.Q0      = [88.295*d 0 -95.622*d 0];   % geometric angles at home
P.L1 = 0.228;  P.L2 = 0.1365;           % [m]
P.BASE_XY = [0.0425 0];                 % J1 axis in world [m]
P.S_SIGN  = [1 -1 -1 1];                % q_sim = s*(q_geom - q0). s_z, s_2 measured;
                                        % s_1, s_3 ASSUMED (+1) - verify in the GUI
P.QLIM_USER = [-150 150; -130 150; -150 150; -180 180];  % user units, ASSUMED

%% Gravity load on the joints in Simscape coordinates (Z only, +z_sim = down)
P.M_Z = 1.842;  P.G = 9.80665;
P.G_SIM = [0 P.M_Z*P.G 0 0];

%% Drive train
P.LEAD = 8e-3;                          % T8, 2 mm pitch x 4 starts
P.N    = [20  2*pi/P.LEAD  16  4.5];    % motor rad per joint unit
P.ETA  = [0.95 0.66 0.95 0.95];         % belt / leadscrew efficiency

%% Motors: 17HS4401 on J1, Z, J2; J3 pancake ASSUMED
P.T_HOLD  = [0.40 0.40 0.40 0.13];
P.I_RATED = [1.7  1.7  1.7  1.0];
P.R_PH    = [1.5  1.5  1.5  2.4];
P.L_PH    = [2.8  2.8  2.8  3.0]*1e-3;
P.J_ROTOR = [54 54 54 54]*1e-7;
P.T_DETENT= [0.022 0.022 0.022 0.015];
P.D_MOT   = [5e-3 5e-3 5e-3 5e-3];      % ASSUMED
P.ROTOR_TEETH = 50;
P.V_SUPPLY = 24;                        % ASSUMED

%% TMC2209
P.USTEP = 16;  P.FULLSTEPS = 200;
P.I_RUN  = [1.0 1.0 1.0 0.7];
P.I_HOLD = [0.5 0.6 0.5 0.35];          % Z >= 0.4 A (leadscrew not self-locking)
P.HOLD_DELAY = 0.5;
P.F_STEP_MAX = 25e3;

%% MT6701 encoder (SSI, 14 bit)
P.ENC_BITS = 14;  P.ENC_NOISE_LSB = 0.5;

%% Friction (typical case, ASSUMED). Gravity and inertia come from Simscape.
P.TC_J   = [0.15 5    0.06  0.015];     % joint Coulomb [N*m] (Z: N)
P.B_J    = [0.005 10  0.005 0.0005];    % joint viscous
P.TC_MOT = [0.005 0.005 0.005 0.005];   % motor bearing [N*m]
P.V_SMOOTH = [0.01 1e-3 0.01 0.01];

%% Backlash / transmission (ASSUMED)
P.BACKLASH = [0.15*d 0.05e-3 0.15*d 0.30*d];
P.K_TRANS  = [2000 5e6 800 50];
P.ZETA_TRANS = 0.1;
P.J_LOAD = [0.0855 1.842 0.0105 0.00025];  % only used for transmission damping

P.NDIAG = 28;   % diagnostic vector length (do not change)
end
