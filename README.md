# SCARA4_Complete

4-axis SCARA liquid-handling robot (`J1` revolute, `Z` prismatic column, `J2` revolute, `J3` revolute, plus a syringe pump): SolidWorks CAD export, Simscape Multibody and pure-MATLAB control/torque simulations, POE-P-GMM kinematic calibration, and MAX32690 C firmware.

## 1. Hardware

| Component | Specification |
|---|---|
| MCU | MAX32690 EV kit |
| Stepper drivers | 4x TMC2209 on one shared UART bus (addresses `0`â€“`3` = `J1`, `Z`, `J2`, `J3`); syringe pump driver on `STEP`/`DIR` only (no UART) |
| Motors | 17HS4401 NEMA17 on `J1`, `Z`, `J2`; pancake NEMA17 on `J3` (**ASSUMED** electrical/detent specs) |
| Encoders | MT6701 14-bit magnetic encoders (SSI) on the motor shafts |

## 2. Requirements

- **Full simulation & Simscape Multibody:** MATLAB **R2025b**, Simulink, Simscape, Simscape Multibody
- **Calibration (`calibration/`) & pure-MATLAB control (`sim/control/`):** base MATLAB only (no toolboxes required); the FOC model `SCARA4_foc_loop.slx` needs Simulink
- **Camera capture (`tools/capture/s4_camera_capture.m`):** MATLAB Support Package for USB Webcams (`regionprops` from Image Processing Toolbox optional; plain centroid fallback included)
- **Calibration plate / pointer CAD generator (`tools/calib_cad/`):** Python `3.12` with `tools/calib_cad/requirements.txt` (`pyyaml==6.0.4`, `numpy==2.5.5`, `matplotlib==3.11.2`, `ezdxf==1.4.5`, `cadquery==2.8.0`)
- **Firmware host test (`firmware/host_test/`):** `gcc` (`make -f Makefile.host`)
- **MCU firmware (`firmware/`):** Analog Devices MSDK / CodeFusion Studio

## 3. Repository map

```
SCARA4_Complete/
â”œâ”€â”€ README.md                    This file
â”œâ”€â”€ AUDIT.md                     Full file audit, helper inventory, and parameter comparison
â”œâ”€â”€ CHANGELOG.md                 Summary of moves, archives, deletions, and additions
â”œâ”€â”€ scara4_paths.m               Central path resolver (XML, STEP dirs, data/results, firmware/include)
â”œâ”€â”€ setup_paths.m                Adds active MATLAB folders and calls calibration/s4_setup
â”œâ”€â”€ cad/
â”‚   â”œâ”€â”€ simscape_export/         Protected SolidWorks Simscape Multibody XML export + 50 STEP parts + DataFile
â”‚   â”œâ”€â”€ solidworks/              Placeholder for native SolidWorks files (*.SLDPRT/*.SLDASM/*.SLDDRW)
â”‚   â”œâ”€â”€ stl/                     Placeholder for STL meshes
â”‚   â””â”€â”€ calibration_fixtures/    Laser-cut plate (DXF/SVG), pointer holder (STL/STEP), V-bit STEP, points.csv, tip_params.csv, sw_views/
â”œâ”€â”€ sim/
â”‚   â”œâ”€â”€ simscape/                CAD-driven Simscape Multibody torque, friction-margin, and static-torque scripts
â”‚   â”‚   â”œâ”€â”€ lib/                 Shared Simscape joint-mapping, rigging, geometry, and trajectory helpers
â”‚   â”‚   â””â”€â”€ control_gui/         Interactive closed- vs open-loop Simscape Multibody GUI + system block
â”‚   â””â”€â”€ control/                 Pure-MATLAB firmware-equivalent control & capture sequence simulations
â”œâ”€â”€ calibration/                 POE / POE-P / POE-GMM calibration, plate sim, dispensing demo, firmware header export
â”œâ”€â”€ firmware/                    MAX32690 C firmware, HAL, TMC2209/MT6701 drivers, and gcc host_test suite
â”‚   â””â”€â”€ bringup/test_motor/      3-axis open-loop bench firmware (CodeFusion Studio project; tested pin map)
â”œâ”€â”€ tools/
â”‚   â”œâ”€â”€ calib_cad/               Python/CadQuery generator producing cad/calibration_fixtures/ from config.yaml
â”‚   â””â”€â”€ capture/                 Serial interface, keyboard V-bit jog logger, and webcam dot capture
â”œâ”€â”€ data/
â”‚   â”œâ”€â”€ measurements/            CSV templates (3-marker and single-point) and column specification
â”‚   â””â”€â”€ results/                 Git-ignored output directory for generated .slx, .mat, .csv, .png, .mp4
â”œâ”€â”€ tests/                       Master test runner (run_all_tests.m)
â”œâ”€â”€ docs/                        Calibration procedure, wiring map, and friction-margin results figure
â”œâ”€â”€ archive/                     Superseded 28 Nov scripts (01-04, common, run_all) and AVI recordings
â””â”€â”€ .github/workflows/           CI workflow building and running firmware/host_test on push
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
| Closed-loop capture sequence sim on calibration plate | `sim/control/SCARA4_calib_capture_sim.m` |
| FOC (field-oriented) single-axis loop in Simulink (`AXIS = 1..4; SCARA4_foc_sim`) | `sim/control/SCARA4_foc_sim.m` + `SCARA4_foc_loop.slx` (see [docs/foc_simulink_model.md](docs/foc_simulink_model.md)) |
| Closed- vs open-loop control on the 3D CAD model | `sim/simscape/control_gui/SCARA4_ControlGUI.m` |
| Simulated calibration on the laser plate (`points.csv`) | `calibration/sim/s4_sim_calib_plate.m` |
| Simulated POE-P-GMM calibration + dispensing demo | `calibration/run_all.m` |
| Regenerate calibration plate & pointer CAD | `cd tools/calib_cad && .\.venv\Scripts\python.exe make_calib_cad.py` (`export_sw_parts.py` for 3D STEPs) |
| Firmware build, wiring & bring-up | [`firmware/README_FIRMWARE.md`](firmware/README_FIRMWARE.md) |
| Open-loop bench firmware, encoder/FOC plan | [`docs/test_motor_analysis.md`](docs/test_motor_analysis.md) |

## 5. Conventions

- world +Z up, gravity `[0 0 -9.80665]`;
- joint zero = exported SolidWorks pose, `q1_0 = +88.295 deg`, `q2_0 = -95.622 deg`;
- `s_z = -1`, `s_2 = -1`;
- `L1 = 228.0 mm`, `L2 = 136.5 mm`, J1 axis `(42.5, 0) mm`;
- axis order `[J1 Z J2 J3]`.

## 6. Key parameters

- **Drive ratios (`[J1 Z J2 J3]`):** `20 / (2*pi/lead) / 16 / 4.5`
- **Z leadscrew:** T8, 2 mm pitch x 4 starts = 8 mm lead, copper nut, efficiency `0.53â€“0.75` (**ASSUMED**); **NOT self-locking** â€” keep drivers enabled or Z will drop.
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
- **3-marker (`calibration/run_all.m`):** nominal `~1.8 mm` -> POE-P `~0.19 mm` -> POE-P-GMM `~0.1 mm` (`0.08â€“0.12 mm` at 150 poses).
- **Laser plate single-point (`s4_sim_calib_plate.m`, 150 train / 50 test dots @ `Z = -70.967 mm`):**
  - Same-direction approach: nominal `2.077 mm` -> POE-P `0.076 mm` -> POE-P-GMM `0.056 mm` (max `0.109 mm`).
  - Random-direction approach: backlash degrades POE-P-GMM to `0.409 mm` (max `0.750 mm`).
  - Extrapolating a flat-plate-only calibration to `Z_joint = 0 mm` (`+71 mm` higher): `0.216 mm` vs `0.067 mm` if a `+40 mm` spacer plane (30 pts) is included.
- **Capture control sequence (`SCARA4_calib_capture_sim.m`, 20 dots with 2 mm approach):** `2.73 s/dot` (`~9.1 min` est. for 200 dots), `0` slips, max lead `0.22` FS, peak STEP `15.3 kHz`.

## 8. Calibration on the real robot

Real-robot calibration uses a `5 mm` cast acrylic plate (`738.90 x 598.00 mm` to fit the `900 x 600 mm` laser bed, `150` train `T001..T150` + `50` test `V001..V050` dots in `cad/calibration_fixtures/points.csv`) and a 3D-printed PETG coaxial holder (`Ã˜3.000 mm` bore, `pointer.stl`) + CNC-turned V-bit pointer (`Ã˜2.700 mm +0/-0.02` shank, `30 deg`, `0.1 mm` tip, `vbit.step`). CAD-measured Z heights (`cad/calibration_fixtures/tip_params.csv`): J3 coupler bottom `+100.967 mm`, pointer protrusion `60.0 mm`, `R.tipZ = +40.967 mm` (replaces the older `0.120 m` ASSUMED value in `s4_params.m` during plate calibration), plate top `-30.000 mm`, contact `Z_joint = -70.967 mm`. Every point is approached from the **same direction** (`2 mm` Z pre-offset) before recording `POSE`, and fitted with `s4_calibrate_single_point.m` (camera variant planned later). See [`docs/calibration_procedure.md`](docs/calibration_procedure.md).

## 9. Verification status

| Component | Status | Notes |
|---|---|---|
| POE-P-GMM algorithm & Python reference | Verified | Matches `calibration/` equations; 3-marker, single-point, and plate FK cross-checks pass |
| Firmware C maths, controller, trajectory, homing, TMC2209/MT6701 | Verified | `firmware/host_test` builds and passes with `gcc` (`ALL HOST TESTS PASSED`) |
| Calibration CAD generator (`tools/calib_cad/`) & outputs | Verified | `points.csv` (200 rows) matches MATLAB `s4_fk` to `2.11e-3 mm` XY (`3`-decimal `config.yaml` rounding) and `7e-15 mm` Z |
| MATLAB calibration, plate sims, consistency, syntax smoke tests | Verified | `setup_paths; run_all_tests`, `s4_sim_calib_plate`, and `SCARA4_calib_capture_sim` all pass in R2025b |
| Simscape Multibody full runs | Partially verified | `SCARA4_static_torque.m` ran on `SCARA4.xml`; `SCARA4_friction_margins_v2` / `SCARA4_ControlGUI` not re-run after restructure |
| `firmware/src/hal_max32690.c` | Not compiled | Needs Analog Devices MSDK / CodeFusion Studio; pin map marked **ASSUMED** (except J1 `P0.7`/`P0.8`) |
| Real-robot hardware calibration & open CAD/laser TODOs | Not done | Laser `kerf_mm` (`software = "RDWorks"`, `bed_w_mm`/`bed_h_mm = 900x600`), `4.0 mm` dowel pins, V-bit caliper check, `camera_mount`, `QLIM`, and `s4_capture_config.m` TODOs remain open |
| Legacy context / CAD guide / control-stack PDF | Not present | Were not in repo; see `AUDIT.md` |
