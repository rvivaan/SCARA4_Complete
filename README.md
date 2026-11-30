# SCARA4_Complete: control stack, torque analysis and calibration

Everything for the 4-DOF SCARA liquid handler in one folder: J1 revolute → Z prismatic (column) → J2 revolute → J3 revolute. The hardware is a MAX32690 controller, 5 × TMC2209 drivers, NEMA 17 steppers (a pancake NEMA 17 on J3), a 14-bit encoder on every motor shaft, and a resistive fill-sensing array.

Base MATLAB runs everything except the Simulink model, which also needs Simulink. No toolboxes are needed (no Statistics, Robotics, Stateflow or Simscape).

## Quick start
```matlab
cd('<path>\SCARA4_Complete')
run_all            % steps 1-4 in order (about 5-10 min in total)
run_all(2)         % one step only
```
Simulink version of step 1:
```matlab
cd 01_control_stack
build_control_stack_model      % creates SCARA4_ControlStack.slx
run_control_stack_simulink
```

## Folder map
| Folder / file | What it does |
|---|---|
| `common/scara4_params.m` | **All parameters** (struct `P`). `[ASSUMED]` marks placeholders to replace |
| `common/cad_mass_model.m` | Group masses/inertias from the CAD + corrections (all pulleys printed, regrouped belts, deleted parts added back) |
| `common/scara4_inverse_dynamics.m` | Motor torques for a joint state (used by steps 2 and 4) |
| `common/torque_speed_limit.m` | Available torque at a motor speed (TMC2209 current vs back-EMF) |
| `01_control_stack/` | The control software stack, as a Simulink model and as an equivalent MATLAB-only runner |
| `02_static_torque_current/static_torque_current.m` | Peak static torque and current over the whole workspace |
| `03_kinematic_calibration/` | POE / POE-P / GMM calibration (Luo, Xian et al., IROS 2023) |
| `04_dynamic_torque_workspace/dynamic_torque_workspace.m` | Worst-case dynamic torque map, plus a Monte Carlo of planner moves on the torque-speed curve |

## 1. Control software stack (`01_control_stack/`)
| Block (`blocks/`) | Rate | Firmware equivalent |
|---|---|---|
| `supervisor_fcn` | 1 kHz | State machine: move → lower → dispense → raise; skips full vials; timeouts |
| `trajectory_planner_fcn` | 1 kHz | IK (elbow −, constant tool angle) + synchronised quintic; outputs **position and velocity** |
| `motor_controller_fcn` | **10 kHz** | 14-bit encoder read → PI on low-pass-filtered position error + velocity feed-forward → STEP generation → **load-angle limiter** → slip bookkeeping; pump steps |
| `stepper_drive4_fcn` | continuous | TMC2209 current regulation + motor torque, including the torque drop at speed |
| `mechanics4_fcn` | continuous | Arm dynamics from the CAD masses; Z with leadscrew efficiency; test knock |
| `dispenser_fcn`, `fill_sensor_fcn` | 1 kHz | Syringe and tubing; level probes → ADG706 → ADC → debounce |
| `kinematics4_fcn` | continuous | Nozzle position and tracking error |

**Feedback loop design:**
- **Command:** w = N·q̇_ref + Kp·e_f + Ki·∫e_f, where e_f is the encoder error through a 5 Hz low-pass filter.
- **Why the filter:** the stepper's own rotor "spring" resonance is around 43 Hz for J1 and almost undamped. An unfiltered loop limit-cycled there in testing.
- **Load-angle limiter:** the driver's field may lead or lag the rotor by at most 0.8 full step, so the motor can never be driven into losing steps.
- **Switch:** `P.closed_loop = 0` gives plain open-loop stepping, for comparison.
- **Test knock:** `P.dist` applies a 12 N·m knock to J1 at 12 s; set `P.dist.T = 0` to remove it.

## Results (independent Python port of the same code)
MATLAB numbers can differ slightly, because the ADC noise is random.

**Step 1: full 9-vial run**
| Case | Result |
|---|---|
| Feedback on, no knock | 8 vials ≈ 410 µL (target 400), full vial 5 skipped, done 39.2 s; nozzle ≤ 0.24 mm while moving, 0.012 mm at rest |
| Feedback on, knock | J1 pushed back 5.7° at the joint, **no steps lost** (the limiter kept the field locked to the rotor), recovered; all 8 vials filled, 8.9 µL spilled, done 39.6 s |
| Open loop, knock | J1 loses 532 full steps (47.9° at the joint); 2.5 vials filled, **5.4 mL spilled**, never finishes |
| Feedback on, 1.6× speed | Done 32.2 s; J2 reaches the 25 kHz STEP limit (this sets the speed ceiling) |

**Step 2: peak static torque and current over the workspace**
Loads: a 2 N horizontal tip force in the worst direction, 5 N vertical, Z lifting 1.83 kg, leadscrew efficiency 0.6, breakaway friction.

| Motor | Static torque | Required current (rms) | Margin at IHOLD (50 %) | Margin at IRUN |
|---|---|---|---|---|
| J1 | 41.5 mN·m | 0.125 A | 4.0× | 8.0× |
| Z | 65.6 mN·m | 0.197 A | 2.5× | 5.1× |
| J2 | 20.2 mN·m | 0.061 A | 8.2× | 16.5× |
| J3 | 2.2 mN·m | 0.012 A | 29× | 58× |
| Pump | 1.6 mN·m | 0.005 A | 104× | 209× |

Without feedback, at IHOLD, the stepper's springiness lets the nozzle deflect up to 0.09 mm (J1) under the 2 N side load. The feedback loop's integrator removes this.

**Step 4: dynamic torque over the workspace (peak motor torque / peak phase current)**
| Motor | Worst case (any pose, peak speed + accel together) | Real planner moves (400 random) | Min margin vs torque-speed curve |
|---|---|---|---|
| J1 | 99 mN·m / 0.42 A | 54 mN·m / 0.23 A | 3.4× (worst case), 6.1× (moves) |
| Z | 96 mN·m / 0.41 A | 82 mN·m / 0.35 A | 3.5×, 4.1× |
| J2 | 60 mN·m / 0.26 A | 41 mN·m / 0.17 A | 5.5×, 8.2× |
| J3 | 29 mN·m / 0.22 A | 25 mN·m / 0.19 A | 4.5×, 5.2× |

The time-domain run (step 1) shows higher peaks: J1 79, Z 150, J2 92 mN·m. Those include rotor-resonance ringing excited by the discrete steps, which rigid-body inverse dynamics doesn't capture. All values stay well below the available torque (333 mN·m; 129 for J3).

**Step 3: calibration.** Your earlier MATLAB run gave a mean nozzle-tip error of about 3.5 mm (CAD) → about 0.32 mm (POE-P); the GMM brings no gain with 50 poses. `choose_K_crossval4` now also prints the POE-P-only ("no GMM") baseline.

## Conventions
- **Control stack:** q1 is the absolute Arm-1 angle (16.7° at the CAD pose), q2 the elbow angle (−55.3°), q3 the J3 angle (0), and z is measured from the CAD height.
- **Calibration package:** all joint values are measured **from the CAD pose** (q = 0), in mm and rad.

## Values to replace with measurements (`[ASSUMED]`)
- Printed-part masses (weigh Arm 1, Arm 2, the Z platform and the couplers)
- 20T motor pulleys, the 8 mm leadscrew lead and its efficiency
- J3 pancake motor ratings
- Friction, joint limits, tip loads, rack position and nozzle offset
- On hardware, measure the encoder-to-field offset at power-up (energise a known microstep, then read the encoder)
