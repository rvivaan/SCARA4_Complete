# Changelog

## 2026-12-06 — Repository Audit, Restructure, Single-Point Calibration & Tooling

### Audit & Documentation
- Added [`AUDIT.md`](AUDIT.md) (file inventory, classification, XML/path audit, duplicated helper comparison, parameter consistency table).
- Rewrote [`README.md`](README.md) with final layout, conventions, key parameters, results, real-robot calibration workflow, and verification status.
- Added [`docs/calibration_procedure.md`](docs/calibration_procedure.md), [`docs/wiring.md`](docs/wiring.md), and `CHANGELOG.md`.
- Note: the legacy project context file (`SCARA4_Project_Context.md`), CAD XML guide, and control-stack PDF were not present in the repository and could not be moved into `docs/`.

### Moved (`git mv`)
- `CAD_sim/` (52 protected CAD export files: `SCARA4.xml`, 50 `*.STEP`, `SCARA4_DataFile.m`) -> `cad/simscape_export/` (atomic folder move).
- `CAD_sim/SCARA4_cad_torque.m` -> `sim/simscape/SCARA4_cad_torque.m`.
- `CAD_sim/SCARA4_friction_margins.m` (already v2) -> `sim/simscape/SCARA4_friction_margins_v2.m`.
- `CAD_sim/SCARA4_static_torque.m` -> `sim/simscape/SCARA4_static_torque.m`.
- `CAD_sim/SCARA4_ctrl_sim/` -> `sim/simscape/control_gui/`.
- `CAD_sim/SCARA4_control_sim.m`, `CAD_sim/scara4_ctrl_params.m` -> `sim/control/`.
- `CAD_sim/SCARA4_friction.avi`, `CAD_sim/SCARA4_torque.avi` -> `archive/recordings/`.
- `SCARA4_POE_GMM/firmware/` -> `firmware/`.
- `SCARA4_POE_GMM/` -> `calibration/`.
- Superseded 28 Nov scripts (`01_control_stack/`, `02_static_torque_current/`, `03_kinematic_calibration/`, `04_dynamic_torque_workspace/`, `common/`, `run_all.m`) -> `archive/` (with `archive/README.md`).

### Deleted (`git rm`)
- Generated files: `CAD_sim/SCARA4_ctrl.slx`, `CAD_sim/SCARA4_ctrl_location.mat`, `CAD_sim/SCARA4_control_drive.png`, `CAD_sim/SCARA4_control_tracking.png`, `CAD_sim/SCARA4_control_results.mat`, `01_control_stack/control_stack_results.mat`, `02_static_torque_current/static_results.mat`, `03_kinematic_calibration/calibrated_model4.mat`, `04_dynamic_torque_workspace/dynamic_results.mat`, `SCARA4_POE_GMM/data/scara4_results.mat`.
- Exact SHA-256 duplicates of `SCARA4_ctrl_sim/*` in `CAD_sim/`: `README.md`, `SCARA4StepperPlant.m`, `SCARA4_ControlGUI.m`, `SCARA4_build_control_model.m`, `scara4_make_traj.m`, `scara4_mb_params.m`.

### Edited
- `.gitignore`: expanded to ignore `data/results/`, `scara4_paths_local.m`, generated `.slx`/`.png`/`.csv`/`.mat`/`SCARA4_DataFile[0-9]*.m`, and `firmware/host_test/s4_host_test*` while keeping `!docs/SCARA4_friction_margins.png`.
- `.gitattributes`: added Git LFS tracking rules for new `*.SLDPRT`, `*.SLDASM`, `*.SLDDRW`, `*.STEP`, `*.stp`, `*.STL` files (existing CAD files remain standard git objects).
- `sim/simscape/*.m`, `sim/simscape/control_gui/*.m`, `sim/control/SCARA4_control_sim.m`, `calibration/run_all.m`, `calibration/visual/s4_demo_*.m`: wired to `scara4_paths()`, `data/results/`, `firmware/include/`, and `sim/simscape/lib/`.
- `sim/control/scara4_ctrl_params.m` & `sim/simscape/control_gui/scara4_mb_params.m`: updated `P.KP(1)` from `30` to `20` (`P.KI(1) = 100`) to match `s4_params.m` and `s4_config.h`.

### Added
- `scara4_paths.m`, `setup_paths.m`
- `sim/simscape/lib/` (15 shared Simscape helper functions)
- `cad/solidworks/README.md`, `cad/stl/README.md`, `cad/calibration_fixtures/README.md`, `data/results/.gitkeep`
- `calibration/cad/s4_find_cad_xml.m`
- `calibration/calibration/s4_calibrate_single_point.m`, `s4_gmm_train_single_point.m`, `s4_load_single_point_csv.m`, `s4_predict_single_point.m`, `calibration/tests/s4_test_single_point.m`
- `tools/capture/s4_capture_config.m`, `s4_serial.m`, `s4_jog_record.m`, `s4_camera_capture.m`
- `tools/calib_cad/README.md`, `tools/calib_cad/config.yaml`
- `data/measurements/README.md`, `template_3marker.csv`, `template_single_point.csv`
- `tests/run_all_tests.m`
- `.github/workflows/firmware.yml`

## 2026-12-06 — Calibration CAD (`calib_cad`) Integration & Simulations

### Moved
- `calib_cad/` Python generator (`checks.py`, `config.yaml`, `export_sw_parts.py`, `kinematics.py`, `make_calib_cad.py`, `plate_gen.py`, `pointer_gen.py`, `README.md`, plus git-ignored `.venv/`) -> `tools/calib_cad/`.
- `calib_cad/outputs/` (26 generated CAD/laser/drawing/CSV/PNG files, including `sw_views/` iterations v1–v4) -> `cad/calibration_fixtures/`.

### Added
- `tools/calib_cad/requirements.txt` (pinned Python 3.12 packages from `.venv`).
- `tools/capture/s4_read_plate_points.m` (supports both `calib_cad` `points.csv` + `tip_params.csv` and legacy CSV schemas).
- `calibration/sim/s4_sim_calib_plate.m` (cross-checks 200-row `points.csv` vs MATLAB `s4_fk`, simulates flat-plate single-point POE-P-GMM for same vs random approach, and evaluates Z-extrapolation with/without a 40 mm spacer).
- `sim/control/SCARA4_calib_capture_sim.m` (firmware-equivalent closed-loop stepper simulation of the 2 mm same-direction capture sequence across plate dots).

### Edited
- `.gitignore`: ignore `.venv/`, `venv/`, `__pycache__/`, `*.pyc`.
- `tools/calib_cad/make_calib_cad.py`, `export_sw_parts.py`, `README.md`: write outputs to `cad/calibration_fixtures/`.
- `scara4_paths.m`, `tools/capture/s4_capture_config.m`, `s4_jog_record.m`, `s4_camera_capture.m`: wired to `cad/calibration_fixtures/points.csv` and `tip_params.csv`.
- `tests/run_all_tests.m`: added Check 5 (`calib plate FK & CSV` cross-check across all 200 points).
- `README.md`, `docs/calibration_procedure.md`, `cad/calibration_fixtures/README.md`: updated layout, quick start, measured `tip_params.csv` heights, simulation results, and open TODOs.
- Adjusted CNC V-bit shank OD to `2.700 mm (+0.000/-0.020 mm)` and FDM PETG pointer bore to `3.000 mm` (`+0.300 mm` CAD clearance, `1.8 mm` knockout hole) in `tools/calib_cad/` and regenerated `cad/calibration_fixtures/`.
- Set `laser.bed_w_mm = 900.0`, `laser.bed_h_mm = 600.0`, and `plate.max_height_mm = 598.0` in `tools/calib_cad/config.yaml` + `kinematics.py`; regenerated `plate.dxf`, `plate.svg`, `points.csv`, and 3D STEPs at `738.90 x 598.00 mm` to fit the `900 x 600 mm` bed.
- Configured `plate.dxf` for **RDWorks** compatibility (`laser.software = "RDWorks"`, `dxf_version = "R2000"`/`AC1015`, `$INSUNITS = 4`, explicit `$EXTMIN`/`$EXTMAX`, `text_as_polylines = true`, `include_hatch = false`, `explicit_entity_colors = true`) in `tools/calib_cad/config.yaml`, `plate_gen.py`, and `checks.py`, and regenerated `cad/calibration_fixtures/plate.dxf`.

## 2026-12-17 - test_motor bring-up project

### Moved
- `test_motor/` (untracked CodeFusion Studio project) -> `firmware/bringup/test_motor/` (no source edits).

### Added
- `firmware/bringup/test_motor/README.md`, `docs/test_motor_analysis.md` (open-loop analysis, differences to `firmware/`, encoder and FOC plan).

### Edited
- `.gitignore`: ignore `firmware/bringup/*/m4/build/` and `flash.log`.
- `README.md`: repo map and doc table.

## 2026-12-19 - FOC loop Simulink model

### Added
- `sim/control/SCARA4_foc_loop.slx`, `SCARA4_foc_build_model.m`, `scara4_foc_params.m`, `SCARA4_foc_sim.m`: single-axis FOC (position / speed / d-q current) loop on a two-phase stepper + drivetrain model, parameters from `scara4_ctrl_params.m`.
- `docs/foc_simulink_model.md`: usage, structure, results, limitations.

### Edited
- `README.md`: script table and requirements.
