# Calibration Plate CAD Generator (`tools/calib_cad/`)

The etched acrylic calibration plate CAD and target coordinate generator (`points.csv`)
is built from a separate prompt. This folder holds its configuration file (`config.yaml`)
with placeholder `TODO` values.

Expected `points.csv` output schema (consumed by `tools/capture/s4_jog_record.m` and
`tools/capture/s4_camera_capture.m`):

```csv
point_id,x_mm,y_mm,z_mm,set
```

Where `x_mm, y_mm, z_mm` are the etched target positions in the robot base frame [mm],
and `set` is `train` or `test`.
