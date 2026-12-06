# Real-Robot Calibration Procedure

This procedure calibrates the physical SCARA4 arm using an etched acrylic calibration plate and exports the fitted model to the MAX32690 firmware.

## 1. Hardware & fixture setup

- **Target plate:** etched acrylic plate mounted rigidly in the robot workspace. Target coordinates (`point_id,x_mm,y_mm,z_mm,set`) are defined in `tools/calib_cad/points.csv` (plate CAD & generator configured via `tools/calib_cad/config.yaml`, built from a separate prompt).
- **Pointer variant (initial):** carbide V-bit (`3.175 mm` shank, `30 deg` included angle, `0.1 mm` tip) mounted concentrically in the J3 tool holder (`P0 = [0; 0; 0]` or measured offset in tool frame).
- **Camera variant (later):** downward-facing USB webcam viewing dark filled dots on the plate at fixed focus height `focus_z_mm` with **manual** exposure and white balance (`tools/capture/s4_camera_capture.m`).

## 2. Firmware preparation

1. Power on and verify TMC2209 UART setup (`OK`) and MT6701 CRC errors (`STATUS` -> `crc_err 0`).
2. Home the robot with `HOME` (homes `Z`, then `J1`, `J2`; `J3` zero is its power-up pose).
3. Switch to open-loop/closed-loop check if first bring-up per [`firmware/README_FIRMWARE.md`](../firmware/README_FIRMWARE.md).

## 3. Data collection rules

- **Same-direction approach (mandatory):** always approach every calibration target from the same direction (default: `2 mm` pre-offset in Z and consistent J1/J2 sign) so joint backlash (`[0.15 deg, 0.05 mm, 0.15 deg, 0.30 deg]` assumed) stays repeatable.
- Collect roughly `150` `train` poses covering the workspace and `50+` `test` poses on independent plate points.

### Option A: Pointer jog capture (`s4_jog_record.m`)
1. Edit `tools/capture/s4_capture_config.m` (`port`, `points_csv`, `out_csv`).
2. In MATLAB:
   ```matlab
   setup_paths
   s4_jog_record()
   ```
3. Jog over each etched target (`Arrows` = J1/J2, `PgUp`/`PgDn` = Z, `1`–`4` = step size), press `a` to execute the `2 mm` same-direction approach, and press `Space` (or `r`) to query `POSE` and append a row to the single-point CSV:
   `q1_deg,z_mm,q2_deg,q3_deg,x_mm,y_mm,z_mm,point_id,set`

### Option B: Automated camera capture (`s4_camera_capture.m`)
1. Calibrate `focus_z_mm`, `mm_per_px`, manual `exposure`, and `white_balance` in `tools/capture/s4_capture_config.m`.
2. Run `s4_camera_capture()` in MATLAB. The script drives each point via nominal IK with a `2 mm` same-direction approach, takes a snapshot at fixed manual exposure/WB, finds the dark dot centroid, rotates the camera offset by model tool yaw, and saves the CSV.

## 4. Fit single-point POE-P-GMM & export to firmware

```matlab
setup_paths
S = s4_params();
P0 = [0; 0; 0];   % tip point in tool frame [m] (replace if offset)
[models, info, err] = s4_calibrate_single_point('data/measurements/captured_single_point.csv', P0, S);

% Export to firmware/include/scara4_calib_params.h
paths = scara4_paths();
s4_export_firmware(info.exportModel, S, fullfile(paths.firmwareInclude, 'scara4_calib_params.h'));
```

Rebuild and flash the MAX32690 firmware. On boot, `kin_self_test()` verifies the exported POE-P-GMM model against the embedded test vectors (`SELFTEST` command).
