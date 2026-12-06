# SCARA4_Complete

MATLAB / Simulink / Simscape Multibody simulation of a 4-axis SCARA liquid-handling robot
(J1 revolute, Z prismatic column, J2 revolute, J3 revolute, plus a syringe pump). The repo holds
the control software stack and trajectory planner, static and dynamic torque analyses, POE-P /
POE-GMM kinematic calibration, and a CAD-driven (Simscape Multibody) torque and friction-margin
check built from the SolidWorks export.

## 1. Hardware

| Item | Details |
|---|---|
| MCU | MAX32690 |
| Drivers | TMC2209. J1, Z, J2 and J3 share one UART bus at addresses 0-3. The syringe pump driver uses STEP/DIR only (no UART). |
| Motors | 17HS4401 NEMA17 on J1, Z and J2; pancake NEMA17 on J3 |
| Feedback | 14-bit encoders on the motor shafts |

## 2. Requirements

- MATLAB (TODO: confirm release)
- Simulink
- Simscape
- Simscape Multibody

The scripts in `CAD_sim/` need all four. The numbered packages `01`-`04` run in base MATLAB
(`run_all.m`); only the `.slx` control-stack model in `01_control_stack/` also needs Simulink.

## 3. Repo contents

```
SCARA4_Complete/
├── README.md
├── .gitignore
├── .gitattributes
├── run_all.m                         Runs packages 01-04 in order (MATLAB-only versions)
├── common/                           Shared parameters and models
│   ├── scara4_params.m               All parameters (struct P); [ASSUMED] marks placeholders
│   ├── cad_mass_model.m              Group masses / inertias from the CAD, with corrections
│   ├── scara4_inverse_dynamics.m     Motor torques for a joint state
│   └── torque_speed_limit.m          Available torque at a motor speed (TMC2209 current vs back-EMF)
├── 01_control_stack/                 Control software stack and trajectory planner
│   ├── SCARA4_ControlStack.slx       Simulink model of the stack
│   ├── build_control_stack_model.m   Builds SCARA4_ControlStack.slx
│   ├── run_control_stack_simulink.m  Runs the Simulink model
│   ├── run_control_stack_matlab.m    Equivalent MATLAB-only runner (full 9-vial run)
│   ├── plot_control_results.m        Plots the run
│   ├── animate_scara4.m              Animates the run
│   ├── control_stack_results.mat     Saved results of the MATLAB runner
│   └── blocks/                       Block functions: supervisor, trajectory planner, motor
│                                     controller, stepper drive, mechanics, kinematics,
│                                     dispenser, fill sensor
├── 02_static_torque_current/
│   ├── static_torque_current.m       Peak static torque and current over the workspace
│   └── static_results.mat            Saved results
├── 03_kinematic_calibration/         POE / POE-P / POE-GMM calibration
│   ├── main_calibration4.m           Main calibration run
│   ├── check_jacobian4.m             Checks the maths (Eq. 11, POE Jacobian, Arun SVD)
│   ├── choose_K_crossval4.m          Cross-validation of the GMM component count K
│   ├── config_cal4.m                 Calibration settings
│   ├── scara4_nominal.m              Nominal POE twists for the RPRR chain
│   ├── generate_dataset4.m           Simulated measurement dataset
│   ├── make_actual_robot4.m          Simulated "actual" robot with errors
│   ├── actual_pose4.m                Pose of the simulated actual robot
│   ├── calibrated_model4.mat         Saved calibration result
│   └── lib/                          POE / SE(3) helpers, POE-P and POE full-pose fits, GMM / GMR
├── 04_dynamic_torque_workspace/
│   ├── dynamic_torque_workspace.m    Worst-case dynamic torque map + Monte Carlo of planner moves
│   └── dynamic_results.mat           Saved results
├── CAD_sim/                          SolidWorks -> Simscape Multibody export and CAD-based scripts
│   ├── SCARA4.xml                    Simscape Multibody export of the robot
│   ├── *_sldprt.STEP                 Part geometry referenced by the .xml
│   ├── SCARA4_DataFile.m             Data file written by smimport for the .xml
│   ├── SCARA4_cad_torque.m           Basic gravity + inertia torque run on the CAD model
│   ├── SCARA4_friction_margins.m     Current friction / detent / margin script (header: v2)
│   ├── SCARA4_static_torque.m        Static motor torque and margin on an x-y grid of workspace points
│   ├── SCARA4_friction.avi           Recording of the friction run (TODO: confirm source)
│   └── SCARA4_torque.avi             Recording of the torque run (TODO: confirm source)
└── docs/
    └── SCARA4_friction_margins.png   Latest friction-margin plot (used below)
```

> **Note on the friction script name.** The current friction/margin script is stored as
> `CAD_sim/SCARA4_friction_margins.m`. Its header says `SCARA4_friction_margins_v2.m` and lists the
> v2 changes; there is no separate file called `SCARA4_friction_margins_v2.m` in the repo.
> TODO: confirm whether it should be renamed.

The scripts rebuild these files on every run (they are git-ignored): `SCARA4_torque.slx`,
`SCARA4_friction.slx`, `scara4_placeholder.stl`, `SCARA4_cad_torque.png`,
`SCARA4_cad_torque_results.mat`, `SCARA4_friction_margins.csv/.mat`, `SCARA4_static_cad_torque.slx`,
`SCARA4_static_torque.png/_margin.png/.csv/.mat`, plus `slprj/` and `*.slxc`.
The run also writes `SCARA4_friction_margins.png` into `CAD_sim/`; copy it to `docs/` if you want
to update the README image.

## 4. Quick start

```matlab
% 1. Clone
%    git clone <repo-url> SCARA4_Complete
% 2. Open MATLAB in the folder that holds the .xml and STEP files
cd('<path>\SCARA4_Complete\CAD_sim')
% 3. Run the friction / margin script (v2)
SCARA4_friction_margins
```

Settings at the top of the script:

- `MODE = 'torque'` (default): imports the .xml, runs the prescribed test path through inverse
  dynamics, adds friction and detent afterwards, and prints and plots the margins for the Low /
  Typical / High friction cases.
- `MODE = 'identify'`: moves J1, Z, J2 and J3 one at a time, in that order, so you can see which
  Simscape joint block belongs to which axis. Use it if the automatic mapping fails.
- `JOINT_MAP = {}`: map the Simscape joint blocks to J1, Z, J2, J3 automatically. Otherwise give
  the block names in the order `{J1, Z, J2, J3}`.

The basic gravity-and-inertia run is `SCARA4_cad_torque.m` in the same folder.

**Static torque over the workspace:** `SCARA4_static_torque.m` (same folder, same `MODE` /
`JOINT_MAP` settings). It solves the IK for an x-y grid (`GRID_MM`) of reachable J3-axis positions
at a few Z heights (`Z_UP_MM`). In one simulation it holds the robot still at each point and reads
the CAD gravity load. It then adds the tip forces (`F_TIP_H`, `F_TIP_V`), breakaway friction
(Low / Typical / High) and detent, and reports the static motor torque and margin at every point
(`SCARA4_static_torque.csv`, plus `.png` maps). The joint limits, tip forces and `S_1` (J1 sign)
are ASSUMED and marked TODO in the script. The other
packages run from the repo root with `run_all` (or `run_all(2)` for one step).

## 5. Model conventions

- World +Z is up; gravity [0 0 -9.80665].
- Joint zero = the exported SolidWorks pose: q1_0 = +88.295 deg,
  q2_0 = -95.622 deg. This differs from the CAD pose used by the older
  calibration code (+16.71 / -38.54 deg).
- Sign factors: s_z = -1 (+z_sim points down), s_2 = -1 (q2_sim = -95.6 deg is
  the straight arm).
- L1 = 228.0 mm, L2 = 136.5 mm; J1 axis at (42.5, 0) mm.

## 6. Key parameters

| Parameter | Value |
|---|---|
| Belt ratios | J1 20:1, J2 16:1, J3 4.5:1 |
| Z leadscrew | T8, 2 mm pitch x 4 starts = 8 mm lead, copper nut, efficiency 0.53-0.75 |
| Z moving mass | 1.842 kg (18.1 N) |
| J1 worst-case inertia | about 0.10 kg*m^2 |
| 17HS4401 (J1, Z, J2) | 0.40 N*m, 1.7 A, 1.5 ohm, 2.8 mH, rotor 54 g*cm^2, detent 22 mN*m |
| Available torque at IRUN = 1.0 A | 235 mN*m |
| J3 pancake motor | **ASSUMED** (no datasheet yet) |
| All friction values (Coulomb, viscous, Z bearing) | **ASSUMED** (Low / Typical / High cases) |

> [!WARNING]
> The Z leadscrew is **NOT self-locking**. Keep the drivers enabled, or the Z axis will drop.

## 7. Latest results (v2)

Worst-instant margin = available torque / needed torque:

| Axis | Low  | Typical | High |
|------|------|---------|------|
| J1   | 5.2x | 4.3x    | 3.1x |
| Z    | 4.0x | 3.3x    | 2.1x |
| J2   | 7.4x | 6.2x    | 4.6x |
| J3   | 4.9x | 3.7x    | 2.5x |

All axes pass the 2x target. Friction and detent, not the CAD load, now set the margins.

![Friction margins](docs/SCARA4_friction_margins.png)

## 8. Troubleshooting

- **Missing STEP files.** If a STEP file named in the .xml cannot be found, the scripts
  (with `PLACEHOLDER_GEOMETRY = true`) write placeholder cubes (`scara4_placeholder.stl`) instead.
  Torques are unaffected, because masses and inertias come from the .xml, not the geometry.
- **Simscape block-parameter names differ between releases.** The scripts do not hard-code them;
  they find joint blocks and their dialog parameters by pattern (regular expressions). If no match
  is found, the script prints the available parameter names and stops.
- **"Unrecognized function ad_se3" in `check_jacobian4.m`.** There is no `ad_se3.m` in the repo.
  `03_kinematic_calibration/lib/` holds `Ad_se3.m` (the 6x6 adjoint, upper-case A) and
  `ad_small.m`, which replaced `ad_se3.m` because Windows cannot hold `Ad_se3.m` and `ad_se3.m` in
  the same folder. The current `check_jacobian4.m` calls `ad_small`, not `ad_se3`, so this error
  points to an older copy of the script on the MATLAB path. TODO: confirm.

## 9. Known limitations / TODO

- Friction not yet measured on hardware (all friction values are assumed cases).
- J3 motor datasheet needed (J3 motor values are assumed).
- No backlash model.
- Real-robot calibration not done (calibration runs on simulated data only).
- TODO: confirm MATLAB release.
- TODO: confirm whether `docs/SCARA4_friction_margins.png` came from the v2 run.
