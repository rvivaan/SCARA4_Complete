# SCARA4_Complete Repository Audit

Tracked files audited: **213** (at commit `ccbc26a`). Files > 50 MB: **none** (largest tracked file is `CAD_sim/SCARA4_friction.avi` at 13,035,406 B = 12.43 MiB; largest CAD STEP file is `CAD_sim/GT2 Pulley - 110 teeth - J1_GT2 Pulley - Parametric_Default_sldprt.STEP` at 2,765,471 B = 2.64 MiB).

Classification totals:
- **CAD-PROTECTED**: 52
- **CURRENT**: 97
- **DUPLICATE**: 6
- **GENERATED**: 10
- **SUPERSEDED**: 46
- **UNKNOWN**: 2

## 1 & 2. Full Tracked File Inventory & Classification

### `.` (4 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `.gitattributes` | 66 | **CURRENT** | Repository configuration / documentation / README figure |
| `.gitignore` | 506 | **CURRENT** | Repository configuration / documentation / README figure |
| `README.md` | 10378 | **CURRENT** | Repository configuration / documentation / README figure |
| `run_all.m` | 1631 | **SUPERSEDED** | 28 Nov initial package, unused by any CURRENT script; replaced by SCARA4_POE_GMM / sim/control / sim/simscape |

### `01_control_stack` (7 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `01_control_stack/SCARA4_ControlStack.slx` | 229203 | **SUPERSEDED** | 28 Nov initial package, unused by any CURRENT script; replaced by SCARA4_POE_GMM / sim/control / sim/simscape |
| `01_control_stack/animate_scara4.m` | 1277 | **SUPERSEDED** | 28 Nov initial package, unused by any CURRENT script; replaced by SCARA4_POE_GMM / sim/control / sim/simscape |
| `01_control_stack/build_control_stack_model.m` | 9381 | **SUPERSEDED** | 28 Nov initial package, unused by any CURRENT script; replaced by SCARA4_POE_GMM / sim/control / sim/simscape |
| `01_control_stack/control_stack_results.mat` | 9830305 | **GENERATED** | Generated simulation model/output/cache artifact |
| `01_control_stack/plot_control_results.m` | 3649 | **SUPERSEDED** | 28 Nov initial package, unused by any CURRENT script; replaced by SCARA4_POE_GMM / sim/control / sim/simscape |
| `01_control_stack/run_control_stack_matlab.m` | 3749 | **SUPERSEDED** | 28 Nov initial package, unused by any CURRENT script; replaced by SCARA4_POE_GMM / sim/control / sim/simscape |
| `01_control_stack/run_control_stack_simulink.m` | 1455 | **SUPERSEDED** | 28 Nov initial package, unused by any CURRENT script; replaced by SCARA4_POE_GMM / sim/control / sim/simscape |

### `01_control_stack\blocks` (8 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `01_control_stack/blocks/dispenser_fcn.m` | 802 | **SUPERSEDED** | 28 Nov initial package, unused by any CURRENT script; replaced by SCARA4_POE_GMM / sim/control / sim/simscape |
| `01_control_stack/blocks/fill_sensor_fcn.m` | 1272 | **SUPERSEDED** | 28 Nov initial package, unused by any CURRENT script; replaced by SCARA4_POE_GMM / sim/control / sim/simscape |
| `01_control_stack/blocks/kinematics4_fcn.m` | 652 | **SUPERSEDED** | 28 Nov initial package, unused by any CURRENT script; replaced by SCARA4_POE_GMM / sim/control / sim/simscape |
| `01_control_stack/blocks/mechanics4_fcn.m` | 1785 | **SUPERSEDED** | 28 Nov initial package, unused by any CURRENT script; replaced by SCARA4_POE_GMM / sim/control / sim/simscape |
| `01_control_stack/blocks/motor_controller_fcn.m` | 4555 | **SUPERSEDED** | 28 Nov initial package, unused by any CURRENT script; replaced by SCARA4_POE_GMM / sim/control / sim/simscape |
| `01_control_stack/blocks/stepper_drive4_fcn.m` | 508 | **SUPERSEDED** | 28 Nov initial package, unused by any CURRENT script; replaced by SCARA4_POE_GMM / sim/control / sim/simscape |
| `01_control_stack/blocks/supervisor_fcn.m` | 2024 | **SUPERSEDED** | 28 Nov initial package, unused by any CURRENT script; replaced by SCARA4_POE_GMM / sim/control / sim/simscape |
| `01_control_stack/blocks/trajectory_planner_fcn.m` | 2191 | **SUPERSEDED** | 28 Nov initial package, unused by any CURRENT script; replaced by SCARA4_POE_GMM / sim/control / sim/simscape |

### `02_static_torque_current` (2 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `02_static_torque_current/static_results.mat` | 407 | **GENERATED** | Generated simulation model/output/cache artifact |
| `02_static_torque_current/static_torque_current.m` | 5043 | **SUPERSEDED** | 28 Nov initial package, unused by any CURRENT script; replaced by SCARA4_POE_GMM / sim/control / sim/simscape |

### `03_kinematic_calibration` (9 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `03_kinematic_calibration/actual_pose4.m` | 924 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/calibrated_model4.mat` | 5006 | **GENERATED** | Generated simulation model/output/cache artifact |
| `03_kinematic_calibration/check_jacobian4.m` | 1058 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/choose_K_crossval4.m` | 1336 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/config_cal4.m` | 2932 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/generate_dataset4.m` | 785 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/main_calibration4.m` | 4662 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/make_actual_robot4.m` | 1059 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/scara4_nominal.m` | 525 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |

### `03_kinematic_calibration\lib` (17 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `03_kinematic_calibration/lib/A_matrix.m` | 728 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/lib/Ad_se3.m` | 144 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/lib/ad_small.m` | 244 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/lib/arun_svd.m` | 261 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/lib/calibrate_poe_fullpose.m` | 912 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/lib/calibrate_poe_position.m` | 997 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/lib/exp_twist.m` | 154 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/lib/gmm_train.m` | 1277 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/lib/gmr_predict.m` | 536 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/lib/hat3.m` | 122 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/lib/log_se3.m` | 449 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/lib/poe_fk.m` | 195 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/lib/poe_jacobian.m` | 336 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/lib/predict_pose.m` | 317 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/lib/residual_twists.m` | 447 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/lib/test_point_errors.m` | 285 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |
| `03_kinematic_calibration/lib/twist_hat.m` | 164 | **SUPERSEDED** | 28 Nov calibration package using old CAD pose (+16.71/-38.54 deg), unused by CURRENT files; replaced by SCARA4_POE_GMM |

### `04_dynamic_torque_workspace` (2 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `04_dynamic_torque_workspace/dynamic_results.mat` | 34104 | **GENERATED** | Generated simulation model/output/cache artifact |
| `04_dynamic_torque_workspace/dynamic_torque_workspace.m` | 6417 | **SUPERSEDED** | 28 Nov initial package, unused by any CURRENT script; replaced by SCARA4_POE_GMM / sim/control / sim/simscape |

### `CAD_sim` (70 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `CAD_sim/Arduino Mega case p2_Arduino UNO case p2_Default_sldprt.STEP` | 240585 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Arduino Mega case_Arduino UNO case p1_Default_sldprt.STEP` | 253807 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Arm 1 Cover_Arm 1 Cover_Default_sldprt.STEP` | 152316 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Arm 1_Arm 1_Default_sldprt.STEP` | 311493 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Arm 2 Cover_Arm 2 Cover_Default_sldprt.STEP` | 203709 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Arm 2_Arm 2_Default_sldprt.STEP` | 526908 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Ball Bearing 30x42x7mm_Ball Bearing 30x42x7mm_Default_sldprt.STEP` | 55533 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Ball Bearing 35x47x7mm_Ball Bearing 30x42x7mm_Default_sldprt.STEP` | 55544 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Ball Bearing 608 - 8x22x7mm_Ball Bearing 608 - 8x22x7mm_Default_sldprt.STEP` | 55663 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Base cover_Base cover_Default_sldprt.STEP` | 44569 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Base_Base_Default_sldprt.STEP` | 763569 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/GT2 Belt 200mm_GT2 Belt 400mm_Default_sldprt.STEP` | 37088 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/GT2 Belt 300mm 2_GT2 Belt 400mm_Default_sldprt.STEP` | 37063 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/GT2 Belt 300mm_GT2 Belt 400mm_Default_sldprt.STEP` | 37085 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/GT2 Belt 400mm 2_GT2 Belt 400mm_Default_sldprt.STEP` | 37068 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/GT2 Belt 400mm_GT2 Belt 400mm_Default_sldprt.STEP` | 37051 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/GT2 Pulley - 110 teeth - J1_GT2 Pulley - Parametric_Default_sldprt.STEP` | 2765471 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/GT2 Pulley - 22 - 80 teeth_GT2 Pulley - Parametric_Default_sldprt.STEP` | 2551215 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/GT2 Pulley - 23 - 80 teeth_GT2 Pulley - Parametric_Default_sldprt.STEP` | 2591823 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/GT2 Pulley - 90 teeth - J3_GT2 Pulley - Parametric_Default_sldprt.STEP` | 2278811 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/GT2 Pulley - 92 teeth - J2_GT2 Pulley - Parametric_Default_sldprt.STEP` | 2323113 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/GT2 Pulley - Parametric_GT2 Pulley - Parametric_Default_sldprt.STEP` | 510631 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Gripper Cover_Gripper Cover_Default_sldprt.STEP` | 81732 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Gripper End_Gripper End_Default_sldprt.STEP` | 51192 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Gripper Hand Left_Gripper Hand Left_Default_sldprt.STEP` | 49297 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Gripper Hand Right_Gripper Hand Left_Default_sldprt.STEP` | 49224 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Gripper Mechanism Slider_Gripper Mechanism Slider_Default_sldprt.STEP` | 76493 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Gripper link 1_Gripper link 1_Default_sldprt.STEP` | 27392 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Gripper link 2_Gripper link 2_Default_sldprt.STEP` | 36857 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Gripper rail 6mm_Gripper rail 6mm_Default_sldprt.STEP` | 12035 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Gripper to J3 connector_Gripper to J3 connector_Default_sldprt.STEP` | 109374 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/J1 coupler_J1 coupler_Default_sldprt.STEP` | 266090 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/J2 Coupler_J2 Coupler_Default_sldprt.STEP` | 213933 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/J3 Coupler_J3 Coupler_Default_sldprt.STEP` | 158586 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Lead Screw D8mm L380mm_Lead Screw D8mm L380mm_Default_sldprt.STEP` | 12092 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Linear Bearing 10x19x29mm_Linear Bearing 10x19x29mm_Default_sldprt.STEP` | 68617 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Micro switch_Micro switch_Default_sldprt.STEP` | 155597 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/NEMA 17 Stepper L24mm - 20mm shaft_NEMA 17 Stepper L24mm - 20mm shaft_Default_sldprt.STEP` | 411506 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/README.md` | 1023 | **DUPLICATE** | Exact SHA-256 duplicate of CAD_sim/SCARA4_ctrl_sim/README.md |
| `CAD_sim/SCARA4.xml` | 92568 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/SCARA4StepperPlant.m` | 9208 | **DUPLICATE** | Exact SHA-256 duplicate of CAD_sim/SCARA4_ctrl_sim/SCARA4StepperPlant.m |
| `CAD_sim/SCARA4_ControlGUI.m` | 13585 | **DUPLICATE** | Exact SHA-256 duplicate of CAD_sim/SCARA4_ctrl_sim/SCARA4_ControlGUI.m |
| `CAD_sim/SCARA4_DataFile.m` | 71896 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/SCARA4_build_control_model.m` | 14272 | **DUPLICATE** | Exact SHA-256 duplicate of CAD_sim/SCARA4_ctrl_sim/SCARA4_build_control_model.m |
| `CAD_sim/SCARA4_cad_torque.m` | 25422 | **CURRENT** | Current CAD/Simscape or firmware-equivalent control script |
| `CAD_sim/SCARA4_control_drive.png` | 84974 | **GENERATED** | Generated simulation model/output/cache artifact |
| `CAD_sim/SCARA4_control_results.mat` | 1136308 | **GENERATED** | Generated simulation model/output/cache artifact |
| `CAD_sim/SCARA4_control_sim.m` | 11444 | **CURRENT** | Current CAD/Simscape or firmware-equivalent control script |
| `CAD_sim/SCARA4_control_tracking.png` | 185236 | **GENERATED** | Generated simulation model/output/cache artifact |
| `CAD_sim/SCARA4_ctrl.slx` | 1294396 | **GENERATED** | Generated simulation model/output/cache artifact |
| `CAD_sim/SCARA4_ctrl_location.mat` | 235 | **GENERATED** | Generated simulation model/output/cache artifact |
| `CAD_sim/SCARA4_friction.avi` | 13035406 | **UNKNOWN** | Large AVI video in CAD_sim/ not written by any tracked script (likely manual Mechanics Explorer recording) |
| `CAD_sim/SCARA4_friction_margins.m` | 24169 | **CURRENT** | Current v2 friction/margin script (header is SCARA4_friction_margins_v2.m) |
| `CAD_sim/SCARA4_static_torque.m` | 28669 | **CURRENT** | Current CAD/Simscape or firmware-equivalent control script |
| `CAD_sim/SCARA4_torque.avi` | 8255696 | **UNKNOWN** | Large AVI video in CAD_sim/ not written by any tracked script (likely manual Mechanics Explorer recording) |
| `CAD_sim/Servo Holder_Servo Holder_Default_sldprt.STEP` | 141972 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Servo MG996R Horn_Servo MG996R Horn_Default_sldprt.STEP` | 47868 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Servo Motor MG996R 3D Model_Servo Motor MG996R 3D Model_Default_sldprt.STEP` | 328770 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Smooth Rod Clamp_Smooth Rod Clamp_Default_sldprt.STEP` | 77929 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Smooth Rod D10mm L400mm_Smooth Rod D10mm L400mm_Default_sldprt.STEP` | 12093 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Stepper NEMA 17 -  20mm shaft_Stepper NEMA 17 -  20mm shaft_Default_sldprt.STEP` | 462098 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Thrust Bearing - 40x60x13_Thrust Bearing - 40x60x13_Default_sldprt.STEP` | 416156 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Thrust Bearing 35x52x12mm_Thrust Bearing 35x52x12mm_Default_sldprt.STEP` | 376390 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Top cover_Top cover_Default_sldprt.STEP` | 173405 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Z-axis Bottom Plate_Z-axis Bottom Plate_Default_sldprt.STEP` | 115661 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Z-axis Mount Platform_Z-axis Mount Platform_Default_sldprt.STEP` | 281404 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/Z-axis Top Plate_Z-axis Top Plate_Default_sldprt.STEP` | 182040 | **CAD-PROTECTED** | SolidWorks Simscape Multibody XML export / STEP part / smimport DataFile |
| `CAD_sim/scara4_ctrl_params.m` | 5078 | **CURRENT** | Current CAD/Simscape or firmware-equivalent control script |
| `CAD_sim/scara4_make_traj.m` | 934 | **DUPLICATE** | Exact SHA-256 duplicate of CAD_sim/SCARA4_ctrl_sim/scara4_make_traj.m |
| `CAD_sim/scara4_mb_params.m` | 3447 | **DUPLICATE** | Exact SHA-256 duplicate of CAD_sim/SCARA4_ctrl_sim/scara4_mb_params.m |

### `CAD_sim\SCARA4_ctrl_sim` (6 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `CAD_sim/SCARA4_ctrl_sim/README.md` | 1023 | **CURRENT** | Current CAD/Simscape or firmware-equivalent control script |
| `CAD_sim/SCARA4_ctrl_sim/SCARA4StepperPlant.m` | 9208 | **CURRENT** | Current CAD/Simscape or firmware-equivalent control script |
| `CAD_sim/SCARA4_ctrl_sim/SCARA4_ControlGUI.m` | 13585 | **CURRENT** | Current CAD/Simscape or firmware-equivalent control script |
| `CAD_sim/SCARA4_ctrl_sim/SCARA4_build_control_model.m` | 14272 | **CURRENT** | Current CAD/Simscape or firmware-equivalent control script |
| `CAD_sim/SCARA4_ctrl_sim/scara4_make_traj.m` | 934 | **CURRENT** | Current CAD/Simscape or firmware-equivalent control script |
| `CAD_sim/SCARA4_ctrl_sim/scara4_mb_params.m` | 3447 | **CURRENT** | Current CAD/Simscape or firmware-equivalent control script |

### `SCARA4_POE_GMM` (3 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `SCARA4_POE_GMM/README.md` | 6982 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/run_all.m` | 1523 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/s4_setup.m` | 457 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |

### `SCARA4_POE_GMM\calibration` (14 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `SCARA4_POE_GMM/calibration/s4_arun.m` | 593 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/calibration/s4_calibrate.m` | 1273 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/calibration/s4_calibrate_from_csv.m` | 1297 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/calibration/s4_evaluate.m` | 567 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/calibration/s4_gmm_fit.m` | 1580 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/calibration/s4_gmm_logpdf.m` | 317 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/calibration/s4_gmm_predict.m` | 310 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/calibration/s4_gmm_train.m` | 1945 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/calibration/s4_gmr.m` | 788 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/calibration/s4_identify.m` | 2099 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/calibration/s4_load_measurements.m` | 463 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/calibration/s4_project_twists.m` | 536 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/calibration/s4_residuals.m` | 364 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/calibration/s4_write_measurement_template.m` | 339 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |

### `SCARA4_POE_GMM\config` (1 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `SCARA4_POE_GMM/config/s4_params.m` | 6370 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |

### `SCARA4_POE_GMM\control` (2 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `SCARA4_POE_GMM/control/s4_ctrl_simulate.m` | 4583 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/control/s4_make_traj.m` | 1178 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |

### `SCARA4_POE_GMM\data` (2 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `SCARA4_POE_GMM/data/measurement_template.csv` | 74 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/data/scara4_results.mat` | 5798999 | **GENERATED** | Generated simulation model/output/cache artifact |

### `SCARA4_POE_GMM\export` (1 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `SCARA4_POE_GMM/export/s4_export_firmware.m` | 4140 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |

### `SCARA4_POE_GMM\firmware` (1 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `SCARA4_POE_GMM/firmware/README_FIRMWARE.md` | 3061 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |

### `SCARA4_POE_GMM\firmware\host_test` (3 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `SCARA4_POE_GMM/firmware/host_test/Makefile.host` | 418 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/firmware/host_test/hal_host.c` | 5063 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/firmware/host_test/test_host.c` | 4467 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |

### `SCARA4_POE_GMM\firmware\host_test\test_calib` (2 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `SCARA4_POE_GMM/firmware/host_test/test_calib/rack_targets.json` | 1656 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/firmware/host_test/test_calib/scara4_calib_params.h` | 5541 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |

### `SCARA4_POE_GMM\firmware\include` (10 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `SCARA4_POE_GMM/firmware/include/app.h` | 133 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/firmware/include/controller.h` | 1324 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/firmware/include/gmm_comp.h` | 214 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/firmware/include/hal.h` | 1389 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/firmware/include/kinematics.h` | 592 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/firmware/include/mt6701.h` | 379 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/firmware/include/s4_config.h` | 2902 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/firmware/include/scara4_calib_params.h` | 7905 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/firmware/include/tmc2209.h` | 630 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/firmware/include/trajectory.h` | 466 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |

### `SCARA4_POE_GMM\firmware\src` (9 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `SCARA4_POE_GMM/firmware/src/app.c` | 8350 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/firmware/src/controller.c` | 7378 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/firmware/src/gmm_comp.c` | 1404 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/firmware/src/hal_max32690.c` | 6095 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/firmware/src/kinematics.c` | 5732 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/firmware/src/main.c` | 430 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/firmware/src/mt6701.c` | 1739 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/firmware/src/tmc2209.c` | 3186 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/firmware/src/trajectory.c` | 2494 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |

### `SCARA4_POE_GMM\kinematics` (16 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `SCARA4_POE_GMM/kinematics/s4_Adj.m` | 151 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/kinematics/s4_Y.m` | 435 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/kinematics/s4_Y_paper.m` | 439 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/kinematics/s4_adsmall.m` | 190 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/kinematics/s4_exp.m` | 617 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/kinematics/s4_fk.m` | 449 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/kinematics/s4_hat.m` | 168 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/kinematics/s4_ik.m` | 820 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/kinematics/s4_ik_nominal.m` | 731 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/kinematics/s4_jacobian.m` | 490 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/kinematics/s4_log.m` | 685 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/kinematics/s4_model_fk.m` | 313 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/kinematics/s4_nominal_model.m` | 560 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/kinematics/s4_points.m` | 144 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/kinematics/s4_skew.m` | 174 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/kinematics/s4_wrap.m` | 94 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |

### `SCARA4_POE_GMM\sim` (4 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `SCARA4_POE_GMM/sim/s4_actual_fk.m` | 975 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/sim/s4_actual_robot.m` | 1078 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/sim/s4_measure.m` | 496 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/sim/s4_sample_poses.m` | 190 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |

### `SCARA4_POE_GMM\tests` (1 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `SCARA4_POE_GMM/tests/s4_test_all.m` | 2730 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |

### `SCARA4_POE_GMM\visual` (14 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `SCARA4_POE_GMM/visual/s4_animate_joint_move.m` | 326 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/visual/s4_demo_calibration.m` | 9715 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/visual/s4_demo_dispense.m` | 6436 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/visual/s4_draw_robot.m` | 981 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/visual/s4_draw_scene.m` | 1616 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/visual/s4_geometry.m` | 2304 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/visual/s4_plot_results.m` | 2111 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/visual/s4_prim_bar.m` | 383 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/visual/s4_prim_cyl.m` | 242 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/visual/s4_prim_extrude.m` | 354 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/visual/s4_prim_sphere.m` | 221 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/visual/s4_set_pose.m` | 191 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/visual/s4_setup_axes3d.m` | 370 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |
| `SCARA4_POE_GMM/visual/s4_vial_centers.m` | 223 | **CURRENT** | Current POE-P-GMM calibration MATLAB codebase and MAX32690 firmware |

### `common` (4 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `common/cad_mass_model.m` | 3779 | **SUPERSEDED** | 28 Nov initial package, unused by any CURRENT script; replaced by SCARA4_POE_GMM / sim/control / sim/simscape |
| `common/scara4_inverse_dynamics.m` | 2100 | **SUPERSEDED** | 28 Nov initial package, unused by any CURRENT script; replaced by SCARA4_POE_GMM / sim/control / sim/simscape |
| `common/scara4_params.m` | 8846 | **SUPERSEDED** | 28 Nov initial package, unused by any CURRENT script; replaced by SCARA4_POE_GMM / sim/control / sim/simscape |
| `common/torque_speed_limit.m` | 456 | **SUPERSEDED** | 28 Nov initial package, unused by any CURRENT script; replaced by SCARA4_POE_GMM / sim/control / sim/simscape |

### `docs` (1 files)

| File | Size (bytes) | Class | Reason |
|---|---:|---|---|
| `docs/SCARA4_friction_margins.png` | 109800 | **CURRENT** | Repository configuration / documentation / README figure |

## 3. Comparison Against Expected Inventory

### Missing from the repository
- SolidWorks native files (`*.SLDPRT`, `*.SLDASM`, `*.SLDDRW`) — expected under `cad/solidworks/`.
- Exported STL meshes (`*.STL`) — expected under `cad/stl/`.
- Calibration fixture / etched plate CAD (`cad/calibration_fixtures/`).
- `SCARA4_friction_margins.m` v1 — only v2 exists (`CAD_sim/SCARA4_friction_margins.m`, whose header is `%% SCARA4_friction_margins_v2.m`; renamed to `sim/simscape/SCARA4_friction_margins_v2.m` in Phase 2).
- `SCARA4_Project_Context.md` (project context file), CAD XML guide, and control-stack PDF — not present in git history or working tree.
- `SCARA4_POE_GMM/cad/s4_find_cad_xml.m` — not yet written (created under `calibration/cad/s4_find_cad_xml.m` in Phase 3).
- `tools/calib_cad/` and `tools/capture/` — not present yet (created in Phase 4).
- `firmware/host_test/s4_host_test(.exe)` — not tracked (already absent; ignored via `.gitignore`).
- Note on `SCARA4_POE_GMM/README.md`: mentions `SCARA4_POE_GMM/data/*.mp4` if `V.record = true`, not present.

### Present in the repository but not in the expected CURRENT inventory
- `CAD_sim/SCARA4_static_torque.m` (28,669 B) — **CURRENT**: CAD-driven workspace static torque/margin script added prior to restructure; kept in `sim/simscape/SCARA4_static_torque.m`.
- `CAD_sim/SCARA4_friction.avi` (13,035,406 B) and `CAD_sim/SCARA4_torque.avi` (8,255,696 B) — **UNKNOWN**: large Mechanics Explorer recordings not written by any script; moved to `archive/recordings/` per user confirmation.
- `01_control_stack/` (14 files), `02_static_torque_current/` (2 files), `04_dynamic_torque_workspace/` (2 files), `common/` (4 files), root `run_all.m` — **SUPERSEDED**: 28 Nov initial MATLAB package, verified unused by any CURRENT script (`SCARA4_POE_GMM`, `CAD_sim/*`); archived under `archive/` (with `*_results.mat` deleted as GENERATED).
- `03_kinematic_calibration/` (24 files) — **SUPERSEDED**: 28 Nov calibration package using the old CAD pose (`+16.71 / -38.54 deg`), including `check_jacobian4.m` (which actually calls `ad_small`, not `ad_se3`); verified unused by any CURRENT script; archived under `archive/03_kinematic_calibration/` (with `calibrated_model4.mat` deleted as GENERATED).

## 4. Hard-Coded Paths & CAD XML Lookups

- **Hard-coded absolute paths (`C:\`, `D:\`, `/Users/`, `/home/`):** None found in any tracked `.m`, `.c`, or `.h` file.
- **XML search / `smimport` locations:**
  1. `CAD_sim/SCARA4_cad_torque.m` (lines 21, 73–91): `XML_FILE = 'SCARA4.xml'`, falls back to searching `here` and `here/*/*.xml`, then `cd(x(1).folder)`.
  2. `CAD_sim/SCARA4_friction_margins.m` (lines 27, 89–98): `XML_FILE = ''`, searches `here/*.xml` and `here/*/*.xml`, then `cd(x(1).folder)`.
  3. `CAD_sim/SCARA4_static_torque.m` (lines 38, 134–143): `XML_FILE = ''`, searches `here/*.xml` and `here/*/*.xml`, then `cd(xf(1).folder)`.
  4. `CAD_sim/SCARA4_ctrl_sim/SCARA4_build_control_model.m` (lines 14, 117–130): `find_xml(here)` searches `here`, `here/*`, `up`, `up/*`, errors if 0 or >1 XML found, saves `SCARA4_ctrl.slx` into `xmlDir` and writes `SCARA4_ctrl_location.mat` next to the script.
  5. `CAD_sim/SCARA4_ctrl_sim/SCARA4_ControlGUI.m` (lines 178–197): loads `SCARA4_ctrl_location.mat` from `here` or falls back to `uigetfile('*.xml', ...)` + `SCARA4_build_control_model`.
  6. `calibration/cad/s4_find_cad_xml.m`: did not exist in `SCARA4_POE_GMM/`; created in Phase 3 to search `scara4_paths().cadDir` first.

## 5. Duplicated Helper Functions

| Function | Copies & locations | Differences & canonical choice for `sim/simscape/lib/` |
|---|---|---|
| `getn` | `SCARA4_cad_torque.m:267`, `SCARA4_friction_margins.m:287`, `SCARA4_static_torque.m:355`, `SCARA4_build_control_model.m:196` | Identical one-liner `get_param(b, 'Name')`. |
| `auto_map` | `SCARA4_cad_torque.m:269`, `SCARA4_friction_margins.m:306`, `SCARA4_static_torque.m:357`, `SCARA4_build_control_model.m:198` | `cad_torque` warns if `Z` not between `J1`/`J3`; `friction_margins`/`static_torque` add chain log message; `build_control_model` omits chain log line. Canonical: `SCARA4_friction_margins.m` (newest inverse-dynamics copy, prints joint depths). |
| `joint_depth` | `SCARA4_cad_torque.m:300`, `SCARA4_friction_margins.m:325`, `SCARA4_static_torque.m:376`, `SCARA4_build_control_model.m:216` | Identical Dijkstra-over-port-connectivity algorithm. Canonical: `SCARA4_friction_margins.m`. |
| `nbh`, `nb_names`, `map_by_names`, `conn` | Same 4 files | `cad_torque` has slightly more verbose error string in `map_by_names`; `build_control_model` omits `fprintf` banner in `map_by_names`. Canonical: `SCARA4_friction_margins.m`. |
| `rig_joint` | `SCARA4_cad_torque.m:390`, `SCARA4_friction_margins.m:386`, `SCARA4_static_torque.m:437` | Identical topology; `SCARA4_friction_margins.m` uses compact single-line calls. Canonical: `SCARA4_friction_margins.m`. |
| `set_dyn`, `set_computed`, `set_sense` | `SCARA4_cad_torque.m:530-608`, `SCARA4_friction_margins.m:422-459`, `SCARA4_static_torque.m:473-511` | `cad_torque` prints full parameter table on failure in `set_computed`/`set_sense` and logs matched parameter on success; `friction_margins` is concise (prints parameter list on failure in `set_dyn`). Canonical: `SCARA4_friction_margins.m` (pattern-based lookup preserved for MATLAB release compatibility; note `SCARA4_build_control_model.m` uses distinct forward-dynamics `rig_fd`/`set_enum`/`set_sense_kind` kept local there). |
| `fix_geometry`, `setfile`, `write_cube_stl` | `SCARA4_cad_torque.m:439`, `SCARA4_friction_margins.m:465`, `SCARA4_static_torque.m:516`, `SCARA4_build_control_model.m:276` | `cad_torque` supports `igs\|iges\|sldprt` and warns on `InertiaType='geometry'`, skips rewrite if already on path; `build_control_model` resolves **every** found geometry file to its full path so the saved `.slx` runs from any folder. Canonical: `SCARA4_build_control_model.m` behaviour (resolving all found files to full paths) merged with `.igs\|.iges\|.sldprt` pattern and missing-error guard from `SCARA4_friction_margins.m`. |
| `make_traj` | `SCARA4_cad_torque.m:371`, `SCARA4_friction_margins.m:289`, `SCARA4_control_sim.m:229` | Simscape copies take 5 args `(WP, VMAX, AMAX, DWELL, dt)` and return `[t, q, qd, qdd]`. `SCARA4_control_sim.m` takes 6 args `(WP, VMAX, AMAX, DWELL, FINAL, dt)` and returns `[q, qd]` (kept local in `SCARA4_control_sim.m`). Canonical in `sim/simscape/lib/`: 5-arg version from `SCARA4_friction_margins.m`. |

## 6. Parameter Consistency Audit

Comparison across `scara4_ctrl_params.m`, `scara4_mb_params.m`, `calibration/config/s4_params.m`, and `firmware/include/s4_config.h`:

| Parameter | `scara4_ctrl_params.m` | `scara4_mb_params.m` | `s4_params.m` (`R`/`CT`/`E`) | `s4_config.h` | Status |
|---|---|---|---|---|---|
| `KP` [1/s] | `[30 60 40 80]` | `[30 60 40 80]` | `[20 60 40 80]` | `{20, 60, 40, 80}` | **MISMATCH** on J1 (`30` vs `20`) — fixed to `20` in Phase 3 (approved) |
| `KI` [1/s^2] | `KP.^2/4` (`[225 900 400 1600]`) | `KP.^2/4` (`[225 900 400 1600]`) | `KP.^2/4` (`[100 900 400 1600]`) | `{100, 900, 400, 1600}` | **MISMATCH** on J1 (`225` vs `100`) — fixed via `KP(1)=20` in Phase 3 |
| `LEAD_MAX_FS` / `VEL_FILT` | `0.8` / `0.3` | `0.8` / `0.3` | `0.8` / `0.3` | `0.8f` / `0.3f` | Match |
| `F_CTRL` [Hz] | `1000` | `1000` | `1000` | `1000.0f` | Match |
| `DT_SIM` / step ISR | `25e-6` (40 kHz) | `DT_ROTOR=25e-6` (`DT_BLOCK=50e-6`) | `CT.DT_SIM=1e-4` (comment notes `25e-6` exact) | `S4_F_STEP_ISR=40000.0f` (25 us) | **MISMATCH** (`s4_params.m` uses `1e-4` for speed) — left untouched |
| `N` (gear / screw) | `[20, 2*pi/0.008, 16, 4.5]` | `[20, 2*pi/0.008, 16, 4.5]` | `[20, 2*pi/0.008, 16, 4.5]` | `{20, 785.3981634, 16, 4.5}` | Match |
| `LEAD` [m] / `ETA` | `8e-3` / `[0.95 0.66 0.95 0.95]` | `8e-3` / `[0.95 0.66 0.95 0.95]` | `8e-3` / `[0.95 0.66 0.95 0.95]` | `8 mm` in comment | Match |
| `I_RUN` / `I_HOLD` [A rms] | `[1 1 1 0.7]` / `[0.5 0.6 0.5 0.35]` | `[1 1 1 0.7]` / `[0.5 0.6 0.5 0.35]` | `[1 1 1 0.7]` / `[0.5 0.6 0.5 0.35]` | `{1,1,1,0.7}` / `{0.5,0.6,0.5,0.35}` | Match |
| `HOLD_DELAY` [s] | `0.5` | `0.5` | `0.5` | `TPOWERDOWN=20` (~`0.44 s`) | **MISMATCH** (TMC2209 register quantisation) — left untouched |
| `T_HOLD`, `I_RATED`, `R_PH`, `L_PH`, `J_ROTOR`, `T_DETENT`, `D_MOT`, `V_SUPPLY`, `ROTOR_TEETH`, `USTEP`, `FULLSTEPS`, `F_STEP_MAX`, `ENC_BITS` | Identical across all 3 MATLAB files | Identical | Identical | Matching integer/float defines where applicable | Match |
| `TC_J`, `B_J`, `TC_MOT` | `[0.15 5 0.06 0.015]`, `[0.005 10 0.005 0.0005]`, `0.005*ones(1,4)` | Identical | Identical | — | Match |
| `V_SMOOTH` | `[0.01 5e-4 0.01 0.01]` | `[0.01 1e-3 0.01 0.01]` | `[0.01 5e-4 0.01 0.01]` | — | **MISMATCH** on Z (`1e-3` in `mb_params` vs `5e-4`) — left untouched |
| `BACKLASH`, `K_TRANS`, `ZETA_TRANS` | `[0.15d 0.05e-3 0.15d 0.30d]`, `[2000 5e6 800 50]`, `0.1` | Identical | Identical | — | Match |
| `J_LOAD` | `[NaN 1.842 0.01047 0.00025]` (`J1_INERTIA_AB=[0.0730 0.0270]`) | `[0.0855 1.842 0.0105 0.00025]` | `[NaN 1.842 0.01047 0.00025]` | — | **MISMATCH** (`mb_params` fixed `J_LOAD(1)=0.0855` for damping and rounded `J_LOAD(3)=0.0105`) — left untouched |
| `VMAX`, `AMAX` | `[1.5 0.03 2 4]`, `[8 0.4 10 20]` | Identical | Identical | Identical | Match |
| `Q0` [rad], `L1`, `L2` [m] | `[88.295d 0 -95.622d 0]`, `0.228`, `0.1365` | Identical (`BASE_XY=[0.0425 0]`) | Derived from `pJ1..pJ3`: `+88.295d, 0, -95.622d, 0`, `0.2280`, `0.1365` | `scara4_calib_params.h` matches | Match |
| Joint limits [deg/mm] | — | `QLIM_USER=[-150 150; -130 150; -150 150; -180 180]` | `R.qlimUser=[-120 90; -100 100; -50 85; -180 180]` | `S4_QMIN`/`S4_QMAX` from export | **MISMATCH** (`mb_params` wider ASSUMED limits vs `s4_params`) — left untouched |

## Target Layout Deviations (Phase 2)
- `cad/solidworks/`, `cad/stl/`, `cad/calibration_fixtures/`: created with placeholder `README.md` files because those CAD assets are not yet in the repository.
- `CAD_sim/` -> `cad/simscape_export/` moved as one atomic `git mv` after extracting non-CAD scripts, duplicates, generated files, and `.avi` recordings so `SCARA4.xml` and all 50 `*.STEP` files keep their relative references intact.
- `SCARA4_static_torque.m` (present in repo, outside the initial expected list) placed in `sim/simscape/`.
- `SCARA4_friction.avi` and `SCARA4_torque.avi` moved to `archive/recordings/`.
- Superseded 28 Nov packages (`01_control_stack/`, `02_static_torque_current/`, `03_kinematic_calibration/`, `04_dynamic_torque_workspace/`, `common/`, root `run_all.m`) archived under `archive/` with `archive/README.md`.
- `SCARA4_friction_margins.m` (which already contains v2) renamed to `sim/simscape/SCARA4_friction_margins_v2.m`.
