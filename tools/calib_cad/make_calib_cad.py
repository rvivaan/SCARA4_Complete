"""
SCARA4 Calibration CAD Generator Entry Point.
Run one command from tools/calib_cad/ to regenerate everything into ../../cad/calibration_fixtures/:
    .\.venv\Scripts\python.exe make_calib_cad.py
"""

from __future__ import annotations

from pathlib import Path
import yaml

from plate_gen import generate_plate
from pointer_gen import generate_pointer
from checks import run_all_checks


def main() -> None:
    root_dir = Path(__file__).resolve().parent
    cfg_path = root_dir / "config.yaml"
    out_dir = root_dir.parents[1] / "cad" / "calibration_fixtures"
    out_dir.mkdir(parents=True, exist_ok=True)

    with open(cfg_path, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    print("Generating Part A: Calibration Plate (DXF, SVG, PNG, CSV)...")
    plate_res = generate_plate(cfg, out_dir)

    print("Generating Part B: J3 Coaxial Pointer End Effector (STEP, STL, Drawing, tip_params.csv)...")
    ptr_res = generate_pointer(cfg, out_dir)

    print("\n=== VERIFICATION CHECKS ===")
    report = run_all_checks(cfg, plate_res, ptr_res, out_dir)
    for line in report:
        print(line)

    pb = plate_res["plate_bounds"]
    print(f"\nDone. Outputs written to: {out_dir}")
    print(f"Plate dimensions: {pb['width']:.2f} x {pb['height']:.2f} mm (BL = ({pb['xmin']:.2f}, {pb['ymin']:.2f}) mm)")


if __name__ == "__main__":
    main()
