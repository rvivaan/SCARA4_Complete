function C = config_cal4()
%CONFIG_CAL4  Settings for the POE-P-GMM calibration of the 4-DOF SCARA.
%   Units: mm and rad. Joint order q = [q1 (J1, rad); z (mm); q2 (J2, rad); q3 (J3, rad)],
%   all measured FROM THE CAD POSE (q = 0 is the pose in "SCARA Robot 3D Model").
%   (The control stack uses absolute q1 = 16.7 deg + this q1, q2 = -55.3 deg + this q2.)
C.seed = 7;

%% Geometry from the SolidWorks CAD (assembly frame, +Z up) [mm]
C.J1 = [42.5 0];  C.J2 = [260.867 65.575];  C.J3 = [367.631 -19.476];
C.tool_z = 110;                    % height of the tool frame origin on the J3 axis [ASSUMED]

%% Points on the end-effector (tool frame, mm)
C.P0 = [20 0 0; 0 20 0; 0 0 20];   % >= 3 non-collinear markers on the J3 coupler / gripper
C.Pt = [0 0 -60];                  % test point = nozzle tip [ASSUMED]

%% Datasets (as in the paper: 50 training + 50/80/100 test)
C.n_train = 50;  C.n_test = [50 80 100];

%% Sampled joint range, relative to the CAD pose
C.q_min = [deg2rad(-60), -150, deg2rad(-90), deg2rad(-180)];
C.q_max = [deg2rad( 60),  100, deg2rad( 90), deg2rad( 180)];

%% Joint measurement: 14-bit absolute encoder on every motor shaft
%   joint value = encoder angle / transmission ratio -> resolution at the joint:
%   J1 0.0011 deg, Z 0.49 um, J2 0.0014 deg, J3 0.0049 deg. The encoders see the MOTOR,
%   so belt stretch, pulley eccentricity and backlash remain non-geometric errors.
C.enc_cpr = 2^14;
C.N = [20, 2*pi/8, 16, 4.5];       % motor rad per joint unit (J1 20:1, Z 8 mm lead, J2 16:1, J3 4.5:1)

%% Simulated geometric errors of the "real" robot
C.err.axis_tilt_deg = [0.25 0.30 0.35 0.40];      % J1, Z, J2, J3
C.err.axis_shift_mm = [0.4 0 0.6 0.6];            % revolute axis position error (XY)
C.err.ratio_err     = [0.004 0.003 -0.005 0.006]; % belt ratio / leadscrew lead error (fraction)
C.err.q_offset      = [deg2rad(0.3) 0.5 deg2rad(-0.4) deg2rad(0.6)];   % homing offsets
C.err.tool_shift_mm = [0.6 -0.8 1.2];
C.err.tool_rot_deg  = [0.4 -0.3 0.8];

%% Simulated non-geometric errors (functions of q, typical for a printed belt-driven arm)
C.ng.enable     = true;
C.ng.ecc_deg    = [0.30 0.30 0.40];   % printed-pulley eccentricity J1, J2, J3
C.ng.lead_mm    = 0.02;               % leadscrew periodic error (8 mm period)
C.ng.droop_mm   = 1.2;                % z_carriage cantilever droop at full reach (~reach^2)
C.ng.tilt_deg   = 0.15;               % z_carriage tilt in linear-bearing clearance at full reach
C.ng.backlash_deg = 0.01;             % belt backlash, random approach direction (not learnable from q)

%% Measurement noise (markers measured by camera / tracker / touch probe)
C.noise.gauss_mm = 0.03;  C.noise.uniform_mm = 0.02;

%% Stage 2
C.max_iter = 20;  C.tol_step = 1e-9;  C.pinv_tol = 1e-8;
C.rot_weight_mm = 100;               % full-pose POE only: weight of rotation rows [mm/rad]

%% Stage 3
C.K = 5;  C.gmm_reg = 0.1;  C.gmm_iter = 500;  C.K_sweep = 1:8;
end
