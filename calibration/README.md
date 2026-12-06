# SCARA4 – POE-P-GMM kinematic calibration, closed-loop control and visual simulation

MATLAB implementation of **Luo et al., "Robotic Kinematic Calibration with Only Position Data and
Consideration of Non-geometric Errors Using POE-Based Model and Gaussian Mixture Models", IROS 2023**,
applied to the 4-axis SCARA4 (J1, Z, J2, J3), plus the matching **MAX32690 + TMC2209 + MT6701 firmware**.

## Quick start (MATLAB R2019b or newer, no toolboxes)
```matlab
cd SCARA4_POE_GMM
s4_setup          % adds the folders to the path
run_all           % self-tests -> visual calibration -> results -> visual dispensing job -> firmware export
```
Run time is about 3–6 min; most of it is the control simulation of the dispensing job.
For a fast run without animation, set `S.V.animate = false` in `config/s4_params.m`.
To record MP4 videos into `data/`, set `S.V.record = true`.

## What you see
1. **Calibration (3-D animation):** the robot visits measurement poses while the measurement system
   measures the three tool markers. The identified joint axes are drawn with their errors magnified ×100.
   The GMM components are shown over the J1–J2 plane. On test poses, arrows (×100) show each model's
   error at the test point.
2. **Results (paper layout):** Fig. 2 (a, b) error per configuration, and Table I mean errors for the
   Nominal, POE, POE-P, POE-GMM and POE-P-GMM models.
3. **Dispensing job (3-D animation):** 8 vials of the 3×3 rack. Joint targets come from the nominal and
   the calibrated model and are executed by the firmware-equivalent closed-loop stepper controller on the
   simulated real robot. The plots show the nozzle landing error per vial and the tool-tip error over time.

Python reference run of the same algorithm and settings (your MATLAB numbers will differ slightly
because the random draws differ):

| Mean test-point error | Nominal | POE-P | POE-P-GMM |
|---|---|---|---|
| 150 training poses | ≈1.8 mm | ≈0.18–0.20 mm | ≈0.08–0.12 mm |
| 50 training poses (as in the paper) | ≈1.8 mm | ≈0.20 mm | ≈0.13 mm (K chosen by cross-validation) |

With 50 poses and the paper's fixed K = 7, the GMM overfits and is no better than POE-P. That is why
K is chosen by cross-validation here (`C.Kfixed = []`).

## Folder map
| Folder | Contents |
|---|---|
| `config/` | `s4_params.m` – **every** parameter (geometry, calibration, simulated errors, control, job, visual) |
| `kinematics/` | SE(3) maths, POE forward kinematics, identification Jacobian, nominal + calibrated IK |
| `calibration/` | Stage 2 identification, Stage 3 SVD pose / residuals / GMM (EM) / GMR, evaluation, CSV import for real data |
| `sim/` | Simulated "real" robot (geometric + non-geometric errors, backlash), measurement model |
| `control/` | Trajectory planner and firmware-equivalent closed-loop stepper simulation |
| `visual/` | 3-D robot drawing (POE-driven, optional STL), calibration demo, dispensing demo, result figure |
| `export/` | `s4_export_firmware.m` – writes `firmware/include/scara4_calib_params.h` |
| `tests/` | `s4_test_all.m` – checks the maths (Eq. 11, Jacobian, SVD, IK, GMR, exact recovery) |
| `firmware/` | C firmware for the MAX32690 EV kit + host test with a simulated robot |
| `data/` | Results `.mat`, videos, measurement CSV template |

All MATLAB functions start with `s4_` so they can't clash with toolbox functions. Filenames are unique
even on case-insensitive Windows file systems.

## Paper → code
| Paper | Code |
|---|---|
| Eq. (1)–(4) twists, POE forward kinematics | `s4_hat`, `s4_exp`, `s4_fk`, `s4_nominal_model` |
| Eq. (8) `log(g_a g_n⁻¹)` | `s4_log` |
| Eq. (10)–(12) Y_i, J_i | `s4_Y` (exact, 12×12 matrix exponential; equals the closed form `s4_Y_paper`), `s4_jacobian` |
| Eq. (17) augmented model `g* = e^{ξg(q)} g` | `s4_model_fk` |
| Eq. (19)–(21) GMM, EM | `s4_gmm_fit`, `s4_gmm_logpdf` |
| Eq. (22)–(24) GMR, H_k, a_k, ρ_k | `s4_gmr`, `s4_gmm_predict` |
| Eq. (25)–(35) position-only identification | `s4_identify(..., 'position', ...)` |
| Eq. (37)–(41) SVD pose from points | `s4_arun` |
| Eq. (42)–(43) residuals, training set | `s4_residuals`, `s4_gmm_train` |
| Fig. 1 three-stage procedure | `s4_calibrate` |
| Table I / Fig. 2 | `s4_evaluate`, `s4_plot_results` |

Implementation choices (documented in the code):
- **Truncated SVD** for Eq. (35): the generic 6n+6 POE parameter set has redundant directions, so
  (JᵀJ)⁻¹ is singular.
- **Tool pose update** is the left perturbation `M ← e^{δξst} M`, which gives J_st = Ad(∏e^{ξq}).
- **After each update**, revolute twists keep zero pitch and prismatic twists keep w = 0. The magnitudes
  stay free, so belt-ratio and lead errors are identified.
- **GMM data is standardised**, and K is chosen by 5-fold cross-validation on the marker error.

## Using it on the real robot
1. **Markers:** fix a small rigid fixture with 3 markers to the tool (`R.P0`, in the tool frame), plus a
   4th test point (`R.P0test`).
2. **Measure:** home the robot (`HOME`), move to 150+ poses that cover the workspace, and approach every
   pose **from the same direction** (backlash). At each pose, log the firmware `POSE` reply (joint values
   from the encoders) and the measured marker positions in mm. Fill `data/measurement_template.csv`.
   Any 3-D measurement works as long as it is about 5× better than the accuracy you want: a camera with
   ArUco/ChArUco, a touch probe on a calibrated plate, or a CMM.
3. **Calibrate:** `[models, info, err] = s4_calibrate_from_csv('train.csv', 'test.csv');`
4. **Export:** `s4_export_firmware(models{5}, s4_params, 'firmware/include/scara4_calib_params.h')`,
   then rebuild and flash. At boot the firmware checks its kinematics against the exported test vectors.

## Values to replace (marked ASSUMED in `s4_params.m` / `s4_config.h`)
- **Geometry:** J2/J3 axis heights, tool-tip height and offset, joint limits, marker coordinates.
- **Drive:** J3 motor data, friction, backlash, belt stiffness, supply voltage.
- **Job:** rack position and pitch.
- **Firmware:** pin map, direction and encoder polarity, home switch positions and directions.

## Verification status
| Part | Verified how |
|---|---|
| Algorithm (all 3 stages) | Python reference implementation of the same equations (results above). Eq. (11) closed form = matrix-exponential form to 1e-16. Analytic Jacobian = finite differences. |
| Firmware maths, controller, trajectory, homing, TMC2209 UART frames, MT6701 SSI + CRC | Compiled with gcc (`-Wall -Wextra -Wpedantic`, no warnings) and run against a simulated robot: `firmware/host_test` (14/14 checks pass) |
| MATLAB code | **Not run** (no MATLAB available when it was written). Written to match the verified Python reference and reviewed line by line. Run `s4_test_all` first and send any error message. |
| `firmware/src/hal_max32690.c` | **Not compiled** (needs the Analog Devices MSDK). Check the pin map and MSDK calls (see the header of the file). |
