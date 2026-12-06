# SCARA4_Complete

4-axis SCARA liquid-handling robot (`J1` revolute, `Z` prismatic column, `J2` revolute, `J3` revolute, plus a syringe pump): SolidWorks CAD export, Simscape Multibody and pure-MATLAB control/torque simulations, POE-P-GMM kinematic calibration, and MAX32690 C firmware.

## 1. Hardware

| Component | Specification |
|---|---|
| MCU | MAX32690 EV kit |
| Stepper drivers | 4x TMC2209 on one shared UART bus (addresses `0`–`3` = `J1`, `Z`, `J2`, `J3`); syringe pump driver on `STEP`/`DIR` only (no UART) |
| Motors | 17HS4401 NEMA17 on `J1`, `Z`, `J2`; pancake NEMA17 on `J3` (**ASSUMED** electrical/detent specs) |
| Encoders | MT6701 14-bit magnetic encoders (SSI) on the motor shafts |

## 2. Requirements

- **Full simulation & Simscape Multibody:** MATLAB (**TODO: confirm release**), Simulink, Simscape, Simscape Multibody
- **Calibration (`calibration/`) & pure-MATLAB control (`sim/control/`):** base MATLAB only (no toolboxes required)
- **Camera capture (`tools/capture/s4_camera_capture.m`):** MATLAB Support Package for USB Webcams (`regionprops` from Image Processing Toolbox optional; plain centroid fallback included)
- **Firmware host test (`firmware/host_test/`):** `gcc` (`make -f Makefile.host`)
- **MCU firmware (`firmware/`):** Analog Devices MSDK / CodeFusion Studio

## 3. Repository map

```
SCARA4_Complete/
├── README.md                    This file
├── AUDIT.md                     Full file audit, helper inventory, and parameter comparison
├── CHANGELOG.md                 Summary of moves, archives, deletions, and additions
├── scara4_paths.m               Central path resolver (XML, STEP dirs, data/results, firmware/include)
├── setup_paths.m                Adds active MATLAB folders and calls calibration/s4_setup
├── cad/
│   ├── simscape_export/         Protected SolidWorks Simscape Multibody XML export + 50 STEP parts + DataFile
│   ├── solidworks/              Placeholder for native SolidWorks files (*.SLDPRT/*.SLDASM/*.SLDDRW)
│   ├── stl/                     Placeholder for STL meshes
│   └── calibration_fixtures/    Placeholder for calibration plate CAD
├── sim/
│   ├── simscape/                CAD-driven Simscape Multibody torque, friction-margin, and static-torque scripts
│   │   ├── lib/                 Shared Simscape joint-mapping, rigging, geometry, and trajectory helpers
│   │   └── control_gui/         Interactive closed- vs open-loop Simscape Multibody GUI + system block
│   └── control/                 Pure-MATLAB firmware-equivalent control loop simulation
├── calibration/                 POE / POE-P / POE-GMM calibration, simulated dispensing, firmware header export
├── firmware/                    MAX32690 C firmware, HAL, TMC2209/MT6701 drivers, and gcc host_test suite
├── tools/
│   ├── calib_cad/               Calibration plate generator config (TODO; generator built from separate prompt)
│   └── capture/                 Serial interface, keyboard V-bit jog logger, and webcam dot capture
├── data/
│   ├── measurements/            CSV templates (3-marker and single-point) and column specification
│   └── results/                 Git-ignored output directory for generated .slx, .mat, .csv, .png, .mp4
├── tests/                       Master test runner (run_all_tests.m)
├── docs/                        Calibration procedure, wiring map, and friction-margin results figure
├── archive/                     Superseded 28 Nov scripts (01-04, common, run_all) and AVI recordings
└── .github/workflows/           CI workflow building and running firmware/host_test on push
```

## 4. Quick start

From the repository root in MATLAB:

```matlab
setup_paths
run_all_tests
```

Which script answers which question:

| Question | Script / Guide |
|---|---|
| Torque & margin sizing with friction and detent | `sim/simscape/SCARA4_friction_margins_v2.m` |
| Static motor torque & margin across x-y workspace points | `sim/simscape/SCARA4_static_torque.m` |
| Basic CAD gravity + inertia torque check | `sim/simscape/SCARA4_cad_torque.m` |
| Fast control gain tuning (pure MATLAB) | `sim/control/SCARA4_control_sim.m` |
| Closed- vs open-loop control on the 3D CAD model | `sim/simscape/control_gui/SCARA4_ControlGUI.m` |
| Simulated POE-P-GMM calibration + dispensing demo | `calibration/run_all.m` |
| Firmware build, wiring & bring-up | [`firmware/README_FIRMWARE.md`](firmware/README_FIRMWARE.md) |

## 5. Conventions

- world +Z up, gravity `[0 0 -9.80665]`;
- joint zero = exported SolidWorks pose, `q1_0 = +88.295 deg`, `q2_0 = -95.622 deg`;
- `s_z = -1`, `s_2 = -1`;
- `L1 = 228.0 mm`, `L2 = 136.5 mm`, J1 axis `(42.5, 0) mm`;
- axis order `[J1 Z J2 J3]`.

## 6. Key parameters

- **Drive ratios (`[J1 Z J2 J3]`):** `20 / (2*pi/lead) / 16 / 4.5`
- **Z leadscrew:** T8, 2 mm pitch x 4 starts = 8 mm lead, copper nut, efficiency `0.53–0.75` (**ASSUMED**); **NOT self-locking** — keep drivers enabled or Z will drop.
- **Mass / inertia:** Z moving mass `1.842 kg`; J1 worst-case inertia `~0.10 kg*m^2`.
- **17HS4401 (`J1`, `Z`, `J2`):** `0.40 N*m` holding torque at `1.7 A`, `1.5 ohm`, `2.8 mH`, rotor `54 g*cm^2`, detent `22 mN*m`. At `IRUN = 1.0 A`, available torque is `235 mN*m`.
- **Controller:** `KP = [20 60 40 80]` `1/s`, `KI = KP^2/4 = [100 900 400 1600]` `1/s^2`; `1 kHz` control loop, `40 kHz` step generator ISR (`25 kHz` max STEP rate).
- **ASSUMED values (replace with measurements):** all friction coefficients, backlash (`[0.15 deg, 0.05 mm, 0.15 deg, 0.30 deg]`), transmission stiffness, `J3` pancake motor parameters (`0.13 N*m` @ `1.0 A`, `2.4 ohm`, `3.0 mH`, `54 g*cm^2`, `15 mN*m` detent), `24 V` supply, encoder noise (`0.5 LSB`), joint limits, `J2`/`J3` axis Z heights, nozzle offsets, and `hal_max32690.c` pin map (except J1 `P0.7`/`P0.8`).

## 7. Latest results

### Friction & detent torque margins (`SCARA4_friction_margins_v2.m`)
All axes pass the `2.0x` target across Low / Typical / High assumed friction cases (`Z` High `2.1x` and `J3` High `2.5x` are the tightest):

| Axis | Low | Typical | High |
|---|---|---|---|
| J1 | 5.2x | 4.3x | 3.1x |
| Z | 4.0x | 3.3x | 2.1x |
| J2 | 7.4x | 6.2x | 4.6x |
| J3 | 4.9x | 3.7x | 2.5x |

![Friction margins](docs/SCARA4_friction_margins.png)

### Kinematic calibration (simulated)
- **Nominal:** `~1.8 mm` mean test-point error
- **POE-P:** `~0.19 mm`
- **POE-P-GMM:** `~0.1 mm` (`0.08–0.12 mm` at 150 poses)

## 8. Calibration on the real robot

Real-robot calibration uses an etched acrylic plate and a carbide V-bit pointer (`3.175 mm` shank, `30 deg` angle, `0.1 mm` tip) mounted in the tool, with a camera variant planned later. Every point is approached from the **same direction** (e.g. `2 mm` pre-offset) before recording `POSE` so joint backlash remains repeatable. Data is logged to the single-point CSV format and fitted with `s4_calibrate_single_point.m`. See [`docs/calibration_procedure.md`](docs/calibration_procedure.md).

## 9. Verification status

| Component | Status | Notes |
|---|---|---|
| POE-P-GMM algorithm & Python reference | Verified | Matches `calibration/` equations; 3-marker & single-point test suites pass |
| Firmware C maths, controller, trajectory, homing, TMC2209/MT6701 | Verified | `firmware/host_test` builds and passes with `gcc` (`ALL HOST TESTS PASSED`) |
| MATLAB calibration, parameter consistency, parse smoke tests | Verified | Tested via `setup_paths; run_all_tests` (see test run report) |
| Simscape Multibody full runs | Partially verified | `SCARA4_static_torque.m` ran on `SCARA4.xml`; `SCARA4_friction_margins_v2` / `SCARA4_ControlGUI` not re-run after restructure |
| `firmware/src/hal_max32690.c` | Not compiled | Needs Analog Devices MSDK / CodeFusion Studio; pin map marked **ASSUMED** (except J1 `P0.7`/`P0.8`) |
| Real-robot hardware calibration | Not done | Pending etched plate CAD (`tools/calib_cad/`) and hardware capture |
| Legacy context / CAD guide / control-stack PDF | Not present | Were not in repo; see `AUDIT.md` |
