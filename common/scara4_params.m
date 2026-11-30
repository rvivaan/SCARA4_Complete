%% scara4_params.m
% Parameters of the 4-DOF SCARA liquid handler (CAD: "SCARA Robot 3D Model").
%   Chain : base -> J1 (rev) -> column -> Z (prismatic, 4 rods) -> z_carriage
%           -> J2 (rev) -> link2 -> J3 (rev) -> tool (nozzle)
%   MCU   : MAX32690. Supervisor + trajectory planner at 1 kHz,
%           motor feedback loop + step generation at 10 kHz.
%   Drives: 5 x TMC2209 SilentStepStick: J1, Z, J2, J3, syringe pump
%   Motors: NEMA 17 steppers (pancake NEMA 17 on J3), 14-bit encoder on each shaft
%   Fill  : resistive level-probe array -> ADG706 -> AD8606 -> 12-bit ADC
% Units inside the model: m, kg, rad, s.
% Tags:  [CAD] from SolidWorks | [CALC] derived here
%        [ASSUMED] placeholder -> replace with measured / datasheet value

P = struct();

%% ---------------- Timing ----------------
P.Ts  = 1e-3;                 % supervisor + trajectory planner period [s] (1 kHz)
P.Tfb = 1e-4;                 % motor feedback loop + step generation period [s] (10 kHz)
P.t_start = 0.2;  P.StopTime = 50;

%% ---------------- Geometry [CAD] ----------------
J1 = [42.5; 0];  J2 = [260.867; 65.575];  J3 = [367.631; -19.476];   % joint axes [mm]
P.J1xy = J1/1000;  P.J2xy = J2/1000;  P.J3xy = J3/1000;
P.L1 = norm(J2 - J1)/1000;                      % 0.2280 m
P.L2 = norm(J3 - J2)/1000;                      % 0.1365 m
q1c = atan2(J2(2)-J1(2), J2(1)-J1(1));          % +16.71 deg at the CAD pose
f2c = atan2(J3(2)-J2(2), J3(1)-J2(1));          % -38.54 deg (absolute angle of Arm 2)
P.q_cad  = [q1c; 0; f2c - q1c; 0];              % [q1; z; q2; q3] at the CAD pose
P.elbow  = -1;                                  % CAD pose has q2 < 0
P.phi3_des = f2c;                               % tool orientation kept constant
P.tool_off = [0; 0];                            % nozzle offset from the J3 axis, tool frame [m] [ASSUMED]

%% ---------------- Mass properties [CAD + corrections] ----------------
G = cad_mass_model(false);
gm = 1e-3;  mm = 1e-3;
m1 = G.column.m + G.z_carriage.m;               % body 1 = column + z_carriage (turn about J1)
c1 = (G.column.m*G.column.c + G.z_carriage.m*G.z_carriage.c)/m1;
I1 = G.column.Izz + G.column.m*sum((G.column.c - c1).^2) ...
   + G.z_carriage.Izz + G.z_carriage.m*sum((G.z_carriage.c - c1).^2);
Rz = @(a) [cos(a) -sin(a); sin(a) cos(a)];
a1 = Rz(-q1c)*(c1(:) - J1)*mm;                  % CoM in each body frame [m]
a2 = Rz(-f2c)*(G.link2.c(:) - J2)*mm;
a3 = Rz(-f2c)*(G.tool.c(:) - J3)*mm;
P.mb  = [m1; G.link2.m; G.tool.m]*gm;           % [kg]
P.Ic  = [I1; G.link2.Izz; G.tool.Izz]*gm*mm^2;  % Izz about own CoM [kg m^2]
P.m_z = (G.z_carriage.m + G.link2.m + G.tool.m)*gm;   % mass lifted by Z [kg]
P.g   = 9.81;
% Planar mass-matrix coefficients (see mechanics4_fcn / scara4_inverse_dynamics)
p1 = [P.L1; 0];  p2 = [P.L2; 0];
Wv = {a1, [], []; p1, a2, []; p1, p2, a3};
P.alpha = zeros(3);  P.beta = zeros(3);
for k = 1:3
    for i = 1:k
        for j = 1:k
            u = Wv{k,i};  v = Wv{k,j};
            P.alpha(i,j) = P.alpha(i,j) + P.mb(k)*(u.'*v);
            P.beta(i,j)  = P.beta(i,j)  + P.mb(k)*(u(1)*v(2) - u(2)*v(1));
        end
    end
end

%% ---------------- Transmissions [CALC from CAD tooth counts] ----------------
% J1: 20T -> 80T | 22T -> 110T = 20 : 1     J2: 20T -> 80T | 23T -> 92T = 16 : 1
% J3: 20T -> 90T = 4.5 : 1                   Z : T8 leadscrew, 8 mm lead
% Motor pulley 20T and the 8 mm lead are [ASSUMED].
P.lead_z = 0.008;
P.N      = [20; 2*pi/P.lead_z; 16; 4.5];        % motor rad per joint unit (rad or m)
P.eta_z  = 0.6;                                 % T8 leadscrew efficiency [ASSUMED]

%% ---------------- Motors (axis order J1, Z, J2, J3, Pump) ----------------
% 17HS4401S class (J1, Z, J2, pump): 0.40 N m @ 1.7 A, 1.5 ohm, 2.8 mH, 54 g cm^2
% NEMA 17 pancake (J3):              0.13 N m @ 1.0 A, 3.5 ohm, 4.0 mH, 20 g cm^2 [ASSUMED]
P.T_hold = [0.40; 0.40; 0.40; 0.13; 0.40];
P.I_rate = [1.7;  1.7;  1.7;  1.0;  1.7];
P.Km  = P.T_hold./P.I_rate;                     % N m / A (peak phase current)
P.Rph = [1.5; 1.5; 1.5; 3.5; 1.5];
P.Lph = [2.8; 2.8; 2.8; 4.0; 2.8]*1e-3;
P.Jm  = [54; 54; 54; 20; 54]*1e-7;              % rotor inertia [kg m^2]
P.Bm  = 1e-3*ones(5,1);                         % motor damping [N m s/rad] [ASSUMED]
P.Nr  = 50;                                     % 1.8 deg motors

%% ---------------- TMC2209 ----------------
P.I_rms   = [1.0; 1.0; 1.0; 0.7; 1.0];          % IRUN [A rms] (SilentStepStick <= 1.4 A rms)
P.I_pk    = P.I_rms*sqrt(2);
P.ihold_frac = 0.5;                             % IHOLD = 50 % of IRUN
P.Vs      = 24;                                 % VM [V]
P.usteps  = 16;  P.spr = 200*P.usteps;  P.step_ang = 2*pi/P.spr;
P.f_step_max = 25e3;                            % max STEP frequency per axis [Hz]

%% ---------------- 14-bit encoders + motor feedback loop (10 kHz) ----------------
P.enc_cpr = 2^14;                               % counts per motor revolution
P.closed_loop = 1;                              % 1 = feedback loop on, 0 = open-loop stepping
fs = 2*pi/200;                                  % one full step [rad]
P.Kp    = [10; 10; 10; 10];                     % position gain [1/s] (motor rad/s per rad)
P.Ki    = [20; 20; 20; 20];                     % integral gain [1/s^2]
P.fc_err = 5;                                   % error low-pass filter [Hz] (keeps loop below rotor resonance)
P.ie_max = 2*fs;                                % integrator clamp [rad s]
P.e_db  = 0.5*P.step_ang;                       % deadband: half a microstep (stops hunting)
P.L_max = 0.8*fs;                               % load-angle limit: field may lead rotor by <= 0.8 full step
P.ok_tol = 4*fs;                                % axis "in position" if |error| < 4 full steps (motor)
% Test disturbance: short external load on J1 (knock / collision). P.dist.T = 0 disables it.
P.dist.t0 = 12.0;  P.dist.T = 0.04;  P.dist.tau = [12; 0; 0; 0];   % [N m; N; N m; N m]

%% ---------------- Joint friction [ASSUMED] ----------------
P.Bj    = [0.05; 50; 0.02; 0.005];              % viscous [N m s/rad; N s/m; N m s/rad; N m s/rad]
P.Fc    = [0.10; 8;  0.05; 0.01];               % Coulomb [N m; N; N m; N m]
P.v_eps = [0.02; 0.001; 0.02; 0.02];            % smoothing velocity

%% ---------------- Limits & trajectory planner ----------------
% q1 = absolute Arm-1 angle from +x, z from CAD height, q2 = elbow, q3 = J3 (CAD pose: 16.7 deg, 0, -55.3 deg, 0)
P.q_min = [deg2rad(-90); -0.15; deg2rad(-150); deg2rad(-180)];   % [ASSUMED]
P.q_max = [deg2rad( 90);  0.12; deg2rad( 150); deg2rad( 180)];
P.vmax  = [1.5; 0.03; 2.0; 4.0];                % [rad/s; m/s; rad/s; rad/s]
P.amax  = [8;   0.4;  10;  20];                 % [rad/s^2; m/s^2; ...]
P.T_settle = 0.15;

%% ---------------- Static / workspace analysis loads [ASSUMED] ----------------
P.F_tip_h = 2.0;                                % horizontal tip force (tubing pull, contact) [N]
P.F_tip_v = 5.0;                                % vertical tip force (probe / vial contact) [N]

%% ---------------- Workspace: 3x3 vial rack ----------------
P.pitch = 0.018;  P.rack_c = P.J1xy + [0.250; 0];   % rack centre 250 mm in front of J1 [ASSUMED]
vx = zeros(9,1);  vy = zeros(9,1);  idx = 0;
for r = 1:3
    for c = 1:3
        idx = idx + 1;
        vx(idx) = P.rack_c(1) + (c-2)*P.pitch;  vy(idx) = P.rack_c(2) + (r-2)*P.pitch;
    end
end
P.vial_x = vx;  P.vial_y = vy;
P.z_up = 0;  P.z_dn = -0.015;  P.vial_r = 0.0035;
P.q_home = P.q_cad;
f1 = P.q_home(1);  f2 = f1 + P.q_home(3);  f3 = f2 + P.q_home(4);
tp = P.J1xy + P.L1*[cos(f1); sin(f1)] + P.L2*[cos(f2); sin(f2)] + Rz(f3)*P.tool_off;
P.xyz_home = [tp; P.q_home(2)];

%% ---------------- Syringe pump (axis 5) [ASSUMED] ----------------
P.lead_p = 0.002;  P.A_syr = pi*(0.010/2)^2;  P.ul_per_rev = P.A_syr*P.lead_p*1e9;
P.Jp = 1e-6;  P.Fp = 5;  P.rate_ul = 200;
P.pump_steps_per_s = P.rate_ul/P.ul_per_rev*P.spr;
P.tau_f = 0.05;  P.T_disp_max = 6.0;

%% ---------------- Vials & level probes ----------------
P.A_vial = pi*0.004^2;  P.V_tgt = 400;
P.V0 = zeros(9,1);  P.V0(5) = 420;              % vial 5 pre-filled -> must be skipped
P.n_tap = 4;  P.h_tgt = P.V_tgt*1e-9/P.A_vial;  P.h_tap = P.h_tgt*(1:P.n_tap)'/P.n_tap;
P.R_pu = 47e3;  P.R_seg = 10e3;  P.R_liq = 5e3;  P.R_open = 10e6;  P.V_exc = 3.3;
P.ADC_FS = 1.25;  P.ADC_bits = 12;  P.k_att = 0.9*P.ADC_FS/P.V_exc;
P.noise_lsb = 2;  P.mux_dwell = 2;  P.n_confirm = 3;
Vfull = P.V_exc*P.R_liq/(P.R_liq + P.R_pu);
Vnear = P.V_exc*(P.R_seg + P.R_liq)/(P.R_seg + P.R_liq + P.R_pu);
P.code_th = floor(0.5*(Vfull + Vnear)*P.k_att/P.ADC_FS*(2^P.ADC_bits - 1));

%% ---------------- Initial conditions ----------------
P.cnt0   = round([P.N.*P.q_home; 0]/P.step_ang);
P.theta0 = P.cnt0*P.step_ang;
P.omega0 = zeros(5,1);
clear J1 J2 J3 q1c f2c G gm mm m1 c1 I1 Rz a1 a2 a3 p1 p2 Wv k i j u v fs vx vy idx r c f1 f2 f3 tp Vfull Vnear
