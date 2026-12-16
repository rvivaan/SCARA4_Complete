# SCARA4 Calibration CAD Generator (`tools/calib_cad`)

Script-based generator producing the **5 mm Cast Acrylic Calibration Plate (Part A)** and **3D-Printable J3 Coaxial Pointer End Effector (Part B)** strictly from a single configuration file: [`config.yaml`](config.yaml).

---

## 1. How to Regenerate Everything

Run from `tools/calib_cad/` (recreate the venv with `python -m venv .venv && .\.venv\Scripts\pip install -r requirements.txt` if needed):

```powershell
.\.venv\Scripts\python.exe make_calib_cad.py
.\.venv\Scripts\python.exe export_sw_parts.py   # optional: 3D STEP inspection parts (plate, etched plate, dots, vbit)
```

All generated files are placed in `../../cad/calibration_fixtures/` (existing SolidWorks, XML, and MATLAB files in the repository are never modified):

| Output File (`cad/calibration_fixtures/`) | Description |
| :--- | :--- |
| `plate.dxf` | Laser-ready DXF in **World coordinates [mm]** (`CUT`, `ETCH_FILL`, `ETCH_LINE` layers) |
| `plate.svg` | 1:1 SVG in **mm** (`#FF0000` cut, `#000000` fill etch, `#0000FF` line etch) |
| `plate_preview.png` | High-res layout preview of all dots, labels, cutout, dowels, fiducials, scale check, and rack |
| `reach_check.png` | Reachable workspace (`3°` joint margin + `15 mm` base/column clearance) vs. plate outline |
| `points.csv` | 150 train (`T001..T150`) + 50 test (`V001..V050`) points with nominal IK (`Z=0`, `J3=0`) |
| `pointer.step` | Rigid PETG pointer bracket STEP for inspection / CAD assembly |
| `pointer.stl` | Rigid PETG pointer bracket STL ready for 3D printing |
| `pointer_drawing.png` / `.pdf` | 2-view engineering drawing with critical dimensions and J3 offset |
| `tip_params.csv` | Measured Z heights (`R.tipZ`) and contact height for MATLAB calibration scripts |
| `calib_plate_3d.step` | 3D acrylic plate STEP for SolidWorks assembly check (`export_sw_parts.py`) |
| `calib_plate_3d_etched.step` | 3D acrylic plate STEP with etched dot/ring pockets (`export_sw_parts.py`) |
| `calib_dots_3d.step` | 3D raised compound of all etched calibration markings (`export_sw_parts.py`) |
| `vbit.step` | 3D carbide engraving V-bit STEP (`export_sw_parts.py`) |

---

## 2. Tip Heights for MATLAB (`R.tipZ` & Calibration Height)

From SolidWorks XML/STEP geometry + [`config.yaml`](config.yaml) (`pointer.clamp.protrusion_below_j3_mm = 60.0`):

- **J3 Coupler bottom face at `Z_joint = 0`:** `Z_world = +100.967 mm`
- **Tabletop surface (`Base_Base` bottom):** `Z_world = -35.000 mm`
- **5 mm acrylic plate top surface:** `Z_world = -30.000 mm`
- **Modelled tip XY offset from J3 axis:** **`0.000 mm`** (coaxial via `Ø12.40 mm` pilot in `J3 Coupler` `Ø12.50 mm` bore)
- **Tip World Z at `Z_joint = 0` (`R.tipZ`):** **`+40.967 mm`** (`100.967 - 60.000`)
- **Z-joint position at plate surface contact (`Z_world = -30.000 mm`):** **`Z_joint = -70.967 mm`** (`29.033 mm` margin above assumed `-100 mm` Z limit)

---

## 3. Calibration Plate Origin & Laser Settings

- **Coordinate System:** DXF geometry uses the exact **SolidWorks World coordinate system (mm)**. The plate bottom-left corner (`xmin, ymin`) is etched onto the bottom-left legend on the plate.
- **Mounting:** The acrylic sheet drops around the `Base_Base` (`215 × 140 mm` rounded-right footprint + `2.0 mm` radial cutout clearance) while the robot stays bolted to the tabletop, and locates on two `Ø4.0 mm` dowel pins (`[-135, -70]` and `[140, -70] mm`).
- **Material:** 5 mm **Cast Acrylic** (paper/plastic masking left on during engraving/cutting for crisp edges).
- **Laser Software & DXF Format (RDWorks-ready):**
  - `plate.dxf` uses **DXF `R2000` (`AC1015`)**, millimeter units (`$INSUNITS = 4`), explicit `$EXTMIN`/`$EXTMAX`, explicit ACI entity colors (`1`, `5`, `7`), **`0` `HATCH` entities**, and **`0` `TEXT`/`MTEXT` entities** (all 200 point IDs `T001..T150`, `V001..V050` and plate legends are converted to closed vector `LWPOLYLINE` glyph outlines so RDWorks never drops or shifts text).
  - Recommended RDWorks layer modes (in execution order):
    1. `ETCH_FILL` (`Black ACI 7`, `#000000`) -> **Scan** mode (fills `Ø1.5 mm` dots, `T001..V050` point IDs, `SCALE 250.000`, and legend text).
    2. `ETCH_LINE` (`Blue ACI 5`, `#0000FF`) -> **Cut** mode at low mark power (vector `Ø3.0 mm` rings, fiducials, base outline, arrows).
    3. `CUT` (`Red ACI 1`, `#FF0000`) -> **Cut** mode at through-cut power/speed for 5 mm cast acrylic — **cut LAST** (`738.90 × 598.00 mm` outer contour, base cutout, `Ø4.0 mm` dowel holes; cut speed/power/kerf **TODO**).

---

## 4. 3D Print & Assembly Settings for Pointer (`pointer.stl`)

- **Material:** **PETG** (recommended over PLA for creep resistance under M3 clamping load).
- **Print Orientation:** Print upright with the **flange/pilot face UP** or **flange DOWN** (pilot down requires support only under the `Ø12.40 mm` flange overhang; printing with **top pilot face UP** needs minimal/zero internal support in the `Ø3.000 mm` bore and `38°` cone!).
- **Infill & Perimeters:** **`100%` infill** (`>= 4` perimeters) across the flange, pilot, and clamp boss; layer height `0.16–0.20 mm`.
- **Fit & Tolerance:** Pointer CAD bore is **`Ø3.000 mm`** (`+0.300 mm` CAD clearance over the CNC-turned **`Ø2.700 mm (+0.000/-0.020 mm)`** V-bit shank) so FDM PETG shrinkage (`~0.15–0.25 mm`) yields a clean as-printed slip fit without reaming.
- **Post-Processing & Hardware:**
  1. Test-fit the CNC-turned V-bit (`Ø2.700 mm`) into the as-printed `Ø3.000 mm` bore (chase gently with a `2.8 mm` drill bit only if elephant's foot/over-extrusion occurs).
  2. Insert two **M3 hex nuts** from the bottom drop-in nut traps (`0°` and `90°`).
  3. Seat the `38.0 mm` CNC-turned V-bit (`Ø2.700 mm +0/-0.02`, `30°`, `0.1 mm` tip) firmly up against the internal **`Z = -22.0 mm` hard stop shoulder**, and tighten **two brass-tipped M3 set screws** (or M3 screws with a printed brass/PETG pad) at `90°` to each other.
  4. Fasten to `J3 Coupler` using **4× M4 bolts** on `BCD 67.50 mm` (registering the `Ø12.40 mm` pilot into the `Ø12.50 mm` bore).

---

## 5. Open `TODO` Items in `config.yaml`

Before cutting / final calibration, confirm and replace these `TODO` / provisional entries in [`config.yaml`](config.yaml):

1. `laser.bed_w_mm` & `laser.bed_h_mm`: Set to `900.0 × 600.0 mm` (plate trimmed to `738.90 × 598.00 mm` to fit).
2. `laser.software`: Set to `"RDWorks"` (`dxf_version: "R2000"`, `text_as_polylines: true`, `include_hatch: false`, `explicit_entity_colors: true`). Verify Scan (`ETCH_FILL`) / Cut (`ETCH_LINE`, `CUT`) power & speed in RDWorks before cutting.
3. `laser.kerf_mm`: Measure actual 5 mm acrylic cut kerf (`~0.15–0.25 mm`) if not already compensated in your laser software (`0.0 mm` currently applied).
4. `plate.dowel_pins.diameter_mm`: Confirm `4.0 mm` locating dowel pin diameter (and adjust `positions_world_mm` if your tabletop jig uses specific coordinates).
5. `pointer.vbit.overall_length_mm` & `shank_d_mm`: Confirm CNC V-bit length (`38.0 mm`) and shank diameter (`2.700 mm +0.000/-0.020 mm`) with calipers after turning.
6. `robot.limits_rel_home`: Confirm hardware endstop limits (`J1 [-120, +90]°`, `J2 [-50, +85]°`, `Z [-100, +100] mm`).
7. `pointer.pogo_pin.*`: Disabled by default (`enabled: false`); all dimensions `TODO`.
8. `camera_mount.*`: Disabled by default (`enabled: false`); `model`, `body_diameter_mm`, `working_distance_mm`, `ring_light_od_mm`, `ring_light_id_mm` all `TODO`.
