# Calibration Measurement CSV Templates (`data/measurements/`)

Two measurement CSV formats are supported:

## 1. `template_single_point.csv` (etched acrylic plate + V-bit pointer or camera)
Used by `calibration/calibration/s4_calibrate_single_point.m` and written by `tools/capture/s4_jog_record.m` and `tools/capture/s4_camera_capture.m`.

| Column # | Header | Units / Values | Description |
|---:|---|---|---|
| 1 | `q1_deg` | deg | J1 encoder angle from exported SolidWorks home (from firmware `POSE`) |
| 2 | `z_mm` | mm | Z encoder position from home (+ = up) |
| 3 | `q2_deg` | deg | J2 encoder angle from home |
| 4 | `q3_deg` | deg | J3 encoder angle from home |
| 5 | `x_mm` | mm | Measured target X in robot base frame |
| 6 | `y_mm` | mm | Measured target Y in robot base frame |
| 7 | `z_mm` | mm | Measured target Z in robot base frame |
| 8 | `point_id` | string | Plate target identifier (e.g. `P001`) |
| 9 | `set` | `train` or `test` | Whether this pose is used for calibration fit or hold-out error check |

> **Note:** `z_mm` appears at both column 2 (joint Z) and column 7 (Cartesian Z). `s4_load_single_point_csv.m` parses by column index so duplicate header names are safe.

## 2. `template_3marker.csv` (3 tool markers + optional test point)
Used by `calibration/calibration/s4_calibrate_from_csv.m` and `s4_load_measurements.m`.

- Columns 1–4: `q1_deg, z_mm, q2_deg, q3_deg` (encoder angles/position from firmware `POSE`)
- Columns 5–13: `P1x, P1y, P1z, P2x, P2y, P2z, P3x, P3y, P3z` — base-frame coordinates in **mm** of the three tool markers defined in `S.R.P0`
- Columns 14–16 (optional): `Ptx, Pty, Ptz` — base-frame coordinates in **mm** of the independent test marker `S.R.P0test`

**Rule:** approach every calibration point from the **same direction** so joint backlash stays repeatable.
