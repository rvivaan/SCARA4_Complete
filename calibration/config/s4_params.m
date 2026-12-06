function S = s4_params()
%S4_PARAMS  Every parameter of the SCARA4 calibration + control codebase.
%
%   Units: SI (m, rad, s) unless the name says otherwise.
%   Joint vector everywhere: q = [J1 (rad), Z (m, + = UP), J2 (rad), J3 (rad)],
%   measured from the exported SolidWorks pose (all joints = 0 there).
%   Values marked ASSUMED are placeholders - replace them with measurements.

d = pi/180;

%% ===================== R : robot geometry (nominal) =====================
R.name   = 'SCARA4';
R.jointNames = {'J1','Z','J2','J3'};
R.types  = 'RPRR';                        % revolute / prismatic per joint
R.pJ1 = [0.0425;   0;        0    ];     % J1 axis point (world)      [CAD XML]
R.pJ2 = [0.049285; 0.227899; 0.200];     % J2 axis point; z ASSUMED   [CAD XML xy]
R.pJ3 = [0.184670; 0.210490; 0.200];     % J3 axis point; z ASSUMED   [CAD XML xy]
R.tipZ  = 0.120;                         % tool tip height at Z = 0 [m] ASSUMED
R.tipXY = [0; 0];                        % tool tip offset from J3 axis, tool frame [m] ASSUMED
% derived (kept consistent with the points above)
R.L1 = norm(R.pJ2(1:2) - R.pJ1(1:2));                 % 0.2280
R.L2 = norm(R.pJ3(1:2) - R.pJ2(1:2));                 % 0.1365
a1 = atan2(R.pJ2(2)-R.pJ1(2), R.pJ2(1)-R.pJ1(1));
a2 = atan2(R.pJ3(2)-R.pJ2(2), R.pJ3(1)-R.pJ2(1));
R.q0_geom = [a1, 0, s4_wrap(a2 - a1), 0];             % +88.295 deg, -95.622 deg
R.yaw0 = a2;                                          % tool x-axis along arm 2 at home
% joint limits [deg; mm; deg; deg], relative to home                ASSUMED
R.qlimUser = [-120 90; -100 100; -50 85; -180 180];
R.qlim = R.qlimUser .* [d; 1e-3; d; d];
% measurement points on the end-effector, in the TOOL frame (columns) [m]
R.P0     = [ 30 0 0;  0 30 0;  0 0 30 ]'/1000;       % 3 markers used for calibration
R.P0test = [30; 30; 30]/1000;                          % independent test point (paper: P0^t)

%% ===================== C : calibration settings =====================
C.seed       = 3;
C.nTrain     = 150;          % training poses (paper uses 50; GMM needs ~150 here)
C.nTest      = [50 80 100];  % three independent test sets (paper: datasets 2-4)
C.measNoise  = 0.03e-3;      % measurement noise, std per axis [m]        ASSUMED
C.approach   = 'same';       % 'same' = every pose approached from the same direction
                             % 'random' = random direction (shows backlash damage)
C.maxIter    = 20;           % Stage 2 Gauss-Newton iterations
C.tolStep    = 1e-9;         % stop when the parameter update is this small
C.svdTol     = 1e-6;         % singular values below this x largest are dropped
C.Kfixed     = [];           % [] = choose K by cross-validation; paper uses 7
C.Kcandidates= 1:8;
C.cvFolds    = 5;
C.gmmReg     = 1e-3;         % covariance regularisation (standardised units)
C.gmmRestarts= 5;
C.gmmMaxIter = 300;

%% ===================== E : simulated "actual" robot errors =====================
% Used ONLY by the simulator to create a realistic robot to calibrate.
E.axisTiltDeg   = [0.25 0.20 0.25 0.25];  % joint axis tilt (random direction)
E.axisPosSigma  = 0.4e-3;                 % joint axis position error, std [m]
E.scale         = [1.003 0.998 0.997 1.000]; % belt ratio / lead errors (joint scale)
E.toolRotSigmaDeg = 0.3;  E.toolPosSigma = 0.4e-3;
E.jointOffset   = [0.4*d 0.3e-3 -0.5*d 0.3*d];   % homing offsets
E.eccAmp   = [0.03*d 0 0.04*d 0];  E.eccPhase = [0.7 0 -0.3 0];  % pulley eccentricity
E.ecc2Amp  = 0.02*d;                       % 2nd harmonic on J2
E.sagFullReach = 0.25e-3;                  % tool sag at full reach [m]
E.tiltFullReachDeg = 0.15;                 % structural tilt at full reach
E.reachFull = 0.36;
E.screwWobble = 5e-6;  E.lead = 8e-3;      % lead-screw wobble (not learnable)
E.backlash = [0.15*d 0.05e-3 0.15*d 0.30*d];   % total play at the joint

%% ===================== CT : closed-loop control (firmware-equivalent) =====================
CT.F_CTRL = 1000;  CT.DT_SIM = 1e-4;       % control rate; plant step (25e-6 = exact)
CT.SEED = 1;
CT.KP = [20 60 40 80];  CT.KI = CT.KP.^2/4; % J1 KP = 20 (sweep result)
CT.LEAD_MAX_FS = 0.8;  CT.VEL_FILT = 0.3;
CT.VMAX = [1.5 0.03 2 4];  CT.AMAX = [8 0.4 10 20];
CT.LEAD = 8e-3;  CT.N = [20 2*pi/CT.LEAD 16 4.5];  CT.ETA = [0.95 0.66 0.95 0.95];
CT.Q0 = R.q0_geom;  CT.J1_INERTIA_AB = [0.0730 0.0270];
CT.J_LOAD = [NaN 1.842 0.01047 0.00025];  CT.M_Z = 1.842;  CT.G = 9.80665;
CT.T_HOLD = [0.40 0.40 0.40 0.13];  CT.I_RATED = [1.7 1.7 1.7 1.0];
CT.R_PH = [1.5 1.5 1.5 2.4];  CT.L_PH = [2.8 2.8 2.8 3.0]*1e-3;
CT.J_ROTOR = [54 54 54 54]*1e-7;  CT.T_DETENT = [0.022 0.022 0.022 0.015];
CT.D_MOT = [5e-3 5e-3 5e-3 5e-3];  CT.ROTOR_TEETH = 50;  CT.V_SUPPLY = 24;
CT.USTEP = 16;  CT.FULLSTEPS = 200;
CT.I_RUN = [1.0 1.0 1.0 0.7];  CT.I_HOLD = [0.5 0.6 0.5 0.35];  CT.HOLD_DELAY = 0.5;
CT.F_STEP_MAX = 25e3;  CT.ENC_BITS = 14;  CT.ENC_NOISE_LSB = 0.5;
CT.TC_J = [0.15 5 0.06 0.015];  CT.B_J = [0.005 10 0.005 0.0005];
CT.TC_MOT = [0.005 0.005 0.005 0.005];  CT.V_SMOOTH = [0.01 5e-4 0.01 0.01];
CT.BACKLASH = E.backlash;  CT.K_TRANS = [2000 5e6 800 50];  CT.ZETA_TRANS = 0.1;

%% ===================== J : dispensing job (3x3 vial rack) =====================
J.rackCenter = [0.0425; 0.270];   % rack centre (world xy) [m]           ASSUMED
J.pitch   = 0.025;                % vial pitch [m]                        ASSUMED
J.vialR   = 0.009;  J.vialTopZ = 0.060;  J.tableZ = 0.000;
J.dispZ   = 0.066;                % tool-tip height when dispensing
J.travelZ = 0.080;                % safe travel height (20 mm above the vials)
J.yaw     = R.yaw0;               % keep the tool orientation constant
J.skip    = 5;                    % vial that is skipped (1..9)
J.dwell   = 0.3;                  % dispense time per vial [s]
J.tolerance = 0.5e-3;             % allowed landing error [m]

%% ===================== V : visualisation =====================
V.animate      = true;
V.animPoses    = 20;      % training poses animated (the rest are shown instantly)
V.framesPerMove= 10;
V.magnify      = 100;     % error vectors are drawn this many times longer
V.record       = false;   % true = write MP4 videos into data/
V.stl          = struct('base','', 'column','', 'carriage','', 'link2','', 'tool','');
V.stlScale     = 1e-3;    % STL units -> m (SolidWorks STL is usually mm)

S = struct('R',R,'C',C,'E',E,'CT',CT,'J',J,'V',V);
end
