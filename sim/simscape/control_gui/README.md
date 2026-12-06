# SCARA4 control test - Simscape Multibody + GUI

Closed- vs open-loop stepper control of J1, Z, J2, J3 (MAX32690 + TMC2209 + MT6701)
running on the Simscape Multibody model imported from the SolidWorks XML.

## Files
| File | Purpose |
|---|---|
| SCARA4_ControlGUI.m | GUI: waypoints, gains, run closed/open/compare, plots |
| SCARA4_build_control_model.m | Imports the XML and builds SCARA4_ctrl.slx |
| SCARA4StepperPlant.m | MATLAB System block: controller + step generator + stepper + belt/backlash + friction |
| scara4_mb_params.m | All tunable parameters |
| scara4_make_traj.m | Quintic trajectory planner |

## Run
1. Put this folder inside (or next to) the folder that holds the XML and STEP files.
2. In MATLAB: `SCARA4_ControlGUI`
3. First run builds the model. If several XML files exist, pick one in the dialog.
4. Add waypoints -> Compare both.

Requires Simulink, Simscape, Simscape Multibody. Values marked ASSUMED in
scara4_mb_params.m (friction, backlash, J3 motor, s_1/s_3) must be measured/verified.
