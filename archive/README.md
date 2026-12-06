# Archived / Superseded Files

These items were kept for reference/history and replaced by the current layout:

| Archived item | Replaced by | Notes |
|---|---|---|
| `archive/01_control_stack/` | `sim/control/SCARA4_control_sim.m`, `sim/simscape/control_gui/`, `calibration/control/` | 28 Nov prototype control stack; `control_stack_results.mat` deleted as generated |
| `archive/02_static_torque_current/` | `sim/simscape/SCARA4_static_torque.m` | 28 Nov analytic static torque script; `static_results.mat` deleted as generated |
| `archive/03_kinematic_calibration/` | `calibration/` (`SCARA4_POE_GMM`) | 28 Nov calibration package using old CAD pose (`+16.71 / -38.54 deg`); `calibrated_model4.mat` deleted as generated |
| `archive/04_dynamic_torque_workspace/` | `sim/simscape/SCARA4_friction_margins_v2.m`, `sim/simscape/SCARA4_cad_torque.m` | 28 Nov analytic dynamic torque script; `dynamic_results.mat` deleted as generated |
| `archive/common/` | `sim/control/scara4_ctrl_params.m`, `sim/simscape/control_gui/scara4_mb_params.m`, `calibration/config/s4_params.m` | Shared parameters/dynamics for the 28 Nov scripts |
| `archive/run_all.m` | Individual runners + `tests/run_all_tests.m` | Runner for archived 28 Nov steps 1–4 |
| `archive/recordings/` | — | `SCARA4_friction.avi` and `SCARA4_torque.avi` (manual Mechanics Explorer recordings moved out of `cad/simscape_export/`) |
