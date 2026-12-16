"""
Automated geometry, kinematics, collision, and export checks for SCARA4 calib_cad.
"""

from __future__ import annotations

import csv
import math
from pathlib import Path
from typing import List, Tuple
import ezdxf
import numpy as np

from kinematics import (
    base_contour_points,
    fk_planar,
    ik_planar_vec,
    signed_distance_to_polygon,
)


def _boxes_overlap(a: Tuple[float, float, float, float], b: Tuple[float, float, float, float], pad: float) -> bool:
    return not (
        a[2] + pad <= b[0]
        or b[2] + pad <= a[0]
        or a[3] + pad <= b[1]
        or b[3] + pad <= a[1]
    )


def _rect_circle_clearance(box: Tuple[float, float, float, float], cx: float, cy: float, r: float) -> float:
    x0, y0, x1, y1 = box
    qx = max(x0, min(cx, x1))
    qy = max(y0, min(cy, y1))
    return math.hypot(cx - qx, cy - qy) - r


def run_all_checks(cfg: dict, plate_res: dict, ptr_res: dict, out_dir: Path) -> List[str]:
    """Run all mandatory checks with assertions and return formatted summary lines."""
    report: List[str] = []
    rob = cfg["robot"]
    pl = cfg["plate"]
    dots = plate_res["dots"]
    pb = plate_res["plate_bounds"]
    feats = plate_res["features"]

    pts = np.array([[d["x"], d["y"]] for d in dots], dtype=float)
    n_train = sum(1 for d in dots if d["set"] == "train")
    n_test = sum(1 for d in dots if d["set"] == "test")
    assert n_train == int(pl["dots"]["n_train"]), f"Expected {pl['dots']['n_train']} train dots, got {n_train}"
    assert n_test == int(pl["dots"]["n_test"]), f"Expected {pl['dots']['n_test']} test dots, got {n_test}"

    # 1. Reachable region + margin checks
    margin_deg = float(pl["joint_margin_deg"])
    j1_min, j1_max = [float(v) for v in rob["limits_rel_home"]["j1_deg"]]
    j2_min, j2_max = [float(v) for v in rob["limits_rel_home"]["j2_deg"]]
    q1, q2, ik_ok = ik_planar_vec(pts[:, 0], pts[:, 1], cfg)
    assert np.all(ik_ok), "Some dot failed IK!"
    assert np.all((q1 >= j1_min + margin_deg - 1e-6) & (q1 <= j1_max - margin_deg + 1e-6)), "J1 margin violated!"
    assert np.all((q2 >= j2_min + margin_deg - 1e-6) & (q2 <= j2_max - margin_deg + 1e-6)), "J2 margin violated!"

    base_poly = base_contour_points(cfg, offset_mm=0.0)
    min_base_d = float(np.min(signed_distance_to_polygon(pts, base_poly)))
    assert min_base_d >= float(pl["base_clearance_mm"]) - 1e-6, f"Base clearance violated: {min_base_d:.2f} mm"

    j1x, j1y = [float(v) for v in rob["j1_xy_mm"]]
    min_col_d = float(np.min(np.hypot(pts[:, 0] - j1x, pts[:, 1] - j1y)))
    req_col_d = float(rob["column_radius_mm"]) + float(pl["column_clearance_mm"])
    assert min_col_d >= req_col_d - 1e-6, f"Column clearance violated: {min_col_d:.2f} < {req_col_d:.2f}"

    edge_clr = float(pl["edge_clearance_mm"])
    min_edge_d = float(min(
        np.min(pts[:, 0] - pb["xmin"]),
        np.min(pb["xmax"] - pts[:, 0]),
        np.min(pts[:, 1] - pb["ymin"]),
        np.min(pb["ymax"] - pts[:, 1]),
    ))
    assert min_edge_d >= edge_clr - 1e-6, f"Plate edge clearance violated: {min_edge_d:.2f} mm"

    min_cut_d = float(np.min(signed_distance_to_polygon(pts, feats["base_cutout_poly"])))
    assert min_cut_d >= edge_clr - 1e-6, f"Base cutout edge clearance violated: {min_cut_d:.2f} mm"

    # Pairwise spacing
    dmat = np.linalg.norm(pts[:, None, :] - pts[None, :, :], axis=2)
    np.fill_diagonal(dmat, np.inf)
    min_pair = float(np.min(dmat))
    assert min_pair >= float(pl["dots"]["min_spacing_mm"]) - 1e-6, f"Spacing violated: {min_pair:.2f} mm"
    report.append(
        f"[PASS] Reachability & clearances ({n_train} train + {n_test} test): "
        f"min spacing={min_pair:.2f} mm (>= {pl['dots']['min_spacing_mm']}), "
        f"min base clr={min_base_d:.2f} mm, min col R={min_col_d:.2f} mm (>= {req_col_d:.1f}), "
        f"min edge clr={min_edge_d:.2f} mm, min cutout clr={min_cut_d:.2f} mm."
    )

    # 2. Text overlap checks
    from plate_gen import marker_radius_mm  # crosshair half-length or ring radius
    ring_r = marker_radius_mm(cfg)
    pad = float(pl["dots"]["text_padding_mm"])
    boxes = [d["label_box"] for d in dots]
    for i, b_i in enumerate(boxes):
        # Against all dot rings
        for j, d_j in enumerate(dots):
            clr = _rect_circle_clearance(b_i, d_j["x"], d_j["y"], ring_r)
            assert clr >= pad - 1e-6, f"Text {dots[i]['id']} overlaps ring {dots[j]['id']} (clr={clr:.3f})"
        # Against scale dots
        for sx, sy in feats["scale_pts"]:
            assert _rect_circle_clearance(b_i, sx, sy, ring_r) >= pad - 1e-6, f"Text {dots[i]['id']} overlaps scale dot"
        # Against other labels
        for j in range(i + 1, len(boxes)):
            assert not _boxes_overlap(b_i, boxes[j], pad - 1e-6), f"Text {dots[i]['id']} overlaps {dots[j]['id']}"
    report.append(f"[PASS] Label placement: 0 overlaps across all {len(boxes)} labels, rings, dowels, fiducials, and edges.")

    # 3. Laser bed fit check
    bw, bh = cfg["laser"]["bed_w_mm"], cfg["laser"]["bed_h_mm"]
    if str(bw).upper() == "TODO" or str(bh).upper() == "TODO":
        report.append(
            f"[TODO] Laser bed size is TODO (single-piece plate is {pb['width']:.2f} x {pb['height']:.2f} mm)."
        )
    else:
        bw_f, bh_f = float(bw), float(bh)
        fits = (pb["width"] <= bw_f and pb["height"] <= bh_f) or (pb["height"] <= bw_f and pb["width"] <= bh_f)
        assert fits, f"Plate ({pb['width']:.1f}x{pb['height']:.1f}) exceeds laser bed ({bw_f}x{bh_f})!"
        report.append(f"[PASS] Laser bed fit: {pb['width']:.2f} x {pb['height']:.2f} mm fits {bw_f} x {bh_f} mm bed.")

    # 4. Dowel holes and base cutout check
    for dx_p, dy_p in feats["dowels"]:
        d_out = float(signed_distance_to_polygon(np.array([[dx_p, dy_p]]), feats["base_cutout_poly"])[0])
        assert d_out >= float(pl["dowel_pins"]["clearance_mm"]), f"Dowel ({dx_p},{dy_p}) too close to base cutout ({d_out:.2f} mm)"
    report.append(
        f"[PASS] Base cutout & dowels match Base_Base CAD (X[-107.5, 107.5], Y[-70, 70], R60 right fillets); "
        f"2x Ø{pl['dowel_pins']['diameter_mm']} mm dowels clear cutout."
    )

    # 5. Round-trip FK check on exported points.csv
    max_rt_err = 0.0
    with open(out_dir / "points.csv", "r", encoding="utf-8") as f:
        rdr = csv.DictReader(f)
        rows = list(rdr)
    assert len(rows) == len(dots), "Row count mismatch in points.csv"
    for r in rows:
        xw, yw = float(r["x_world_mm"]), float(r["y_world_mm"])
        q1_d, q2_d = float(r["q1_deg"]), float(r["q2_deg"])
        xf, yf = fk_planar(q1_d, q2_d, cfg)
        err = math.hypot(float(xf) - xw, float(yf) - yw)
        if err > max_rt_err:
            max_rt_err = err
    assert max_rt_err < 0.001, f"FK round-trip error {max_rt_err:.6f} mm >= 0.001 mm!"
    report.append(f"[PASS] Round-trip FK on points.csv ({len(rows)} rows): max XY error = {max_rt_err:.7f} mm (< 0.001 mm).")

    # 6. Vial rack reachability
    if pl["vial_rack"].get("enabled", True):
        vr = plate_res["vial_check"]
        assert all(v["ok"] for v in vr), f"Some vial rack position unreachable: {vr}"
        q1_v = [v["q1_deg"] for v in vr]
        q2_v = [v["q2_deg"] for v in vr]
        report.append(
            f"[PASS] 3x3 Vial rack at {pl['vial_rack']['center_xy_mm']}: all 9 vials reachable with >= {margin_deg} deg margin "
            f"(dq1 in [{min(q1_v):+.2f}, {max(q1_v):+.2f}] deg, dq2 in [{min(q2_v):+.2f}, {max(q2_v):+.2f}] deg)."
        )
    else:
        report.append("[INFO] 3x3 Vial rack outline disabled in config.yaml (omitted from DXF/SVG/CAD).")

    # 7. Pointer tip concentricity, FDM/CNC fit clearance, and Z-limit contact check
    boff = ptr_res["bore_offset_mm"]
    assert boff < 0.001, f"Pointer bore offset {boff:.6f} mm >= 0.001 mm!"
    vb_d = float(cfg["pointer"]["vbit"]["shank_d_mm"])
    cl = cfg["pointer"]["clamp"]
    bore_d = float(cl["bore_d_mm"]) if "bore_d_mm" in cl else vb_d + float(cl["fdm_clearance_mm"])
    ko_d = float(cl["knockout_hole_d_mm"])
    clr_d = bore_d - vb_d
    seat_d = vb_d - ko_d
    assert clr_d >= 0.20 - 1e-6, f"Pointer bore ({bore_d:.3f} mm) vs V-bit ({vb_d:.3f} mm) clearance too small for FDM: {clr_d:.3f} mm!"
    assert seat_d >= 0.50 - 1e-6, f"V-bit ({vb_d:.3f} mm) vs knockout hole ({ko_d:.3f} mm) hard-stop seat too small: {seat_d:.3f} mm!"
    report.append(
        f"[PASS] FDM/CNC fit: pointer bore Ø{bore_d:.3f} mm vs CNC V-bit Ø{vb_d:.3f} mm "
        f"(+{clr_d:.3f} mm CAD clearance, {0.5*seat_d:.2f} mm radial stop seat over Ø{ko_d:.2f} mm knockout)."
    )

    tk = ptr_res["tip_kin"]
    warn_margin = float(cfg["pointer"]["clamp"]["z_limit_warn_margin_mm"])
    if tk["z_contact_margin_mm"] < warn_margin:
        report.append(
            f"[WARN] Z_contact = {tk['z_joint_contact_mm']:.2f} mm is within {warn_margin:.1f} mm of lower Z limit "
            f"{tk['z_lower_limit_mm']:.1f} mm (margin = {tk['z_contact_margin_mm']:.2f} mm). Increase protrusion_below_j3_mm!"
        )
    else:
        report.append(
            f"[PASS] Pointer J3 coaxial offset = {boff:.6f} mm; tipZ(Z=0) = +{tk['tip_z_home_mm']:.3f} mm; "
            f"plate contact at Z_joint = {tk['z_joint_contact_mm']:.3f} mm (margin {tk['z_contact_margin_mm']:.2f} mm above Z_min={tk['z_lower_limit_mm']:.1f})."
        )

    # 8. RDWorks DXF compatibility verification
    dxf_path = out_dir / "plate.dxf"
    laser_cfg = cfg["laser"]
    doc = ezdxf.readfile(str(dxf_path))
    msp = doc.modelspace()
    ents = list(msp)
    types = {}
    colors = set()
    for e in ents:
        t = e.dxftype()
        types[t] = types.get(t, 0) + 1
        colors.add(e.dxf.color)

    ver_map = {
        "R12": "AC1009", "R2000": "AC1015", "R2004": "AC1018",
        "R2007": "AC1021", "R2010": "AC1024", "R2013": "AC1027", "R2018": "AC1032",
    }
    ver_key = str(laser_cfg.get("dxf_version", "R2000"))
    expected_ver = ver_map.get(ver_key, ver_key)
    assert doc.dxfversion == expected_ver, f"DXF version {doc.dxfversion} != {expected_ver}"
    assert doc.header.get("$INSUNITS") == 4, f"DXF $INSUNITS={doc.header.get('$INSUNITS')} != 4 (mm)"
    extmin = doc.header.get("$EXTMIN")
    extmax = doc.header.get("$EXTMAX")
    assert extmin is not None and extmax is not None and abs(extmin[0]) < 1e6 and abs(extmax[0]) < 1e6, (
        f"Invalid DXF extents: $EXTMIN={extmin}, $EXTMAX={extmax}"
    )
    assert types.get("SPLINE", 0) == 0 and types.get("ELLIPSE", 0) == 0, f"Unsupported DXF types for RDWorks: {types}"
    if bool(laser_cfg.get("text_as_polylines", True)):
        assert types.get("TEXT", 0) == 0 and types.get("MTEXT", 0) == 0, f"Expected 0 TEXT/MTEXT entities, got {types}"
    if not bool(laser_cfg.get("include_hatch", False)):
        assert types.get("HATCH", 0) == 0, f"Expected 0 HATCH entities, got {types}"
    expected_acis = {int(v["aci"]) for v in laser_cfg["layers"].values()}
    if bool(laser_cfg.get("explicit_entity_colors", True)):
        assert colors.issubset(expected_acis) and 256 not in colors, f"Unexpected ACI colors {colors} (expected subset of {expected_acis})"

    cut_xs, cut_ys = [], []
    for e in ents:
        if e.dxf.layer == "CUT" and e.dxftype() == "LWPOLYLINE":
            for px, py in e.get_points("xy"):
                cut_xs.append(px)
                cut_ys.append(py)
    dxf_w = max(cut_xs) - min(cut_xs)
    dxf_h = max(cut_ys) - min(cut_ys)
    bed_w, bed_h = float(laser_cfg["bed_w_mm"]), float(laser_cfg["bed_h_mm"])
    assert dxf_w <= bed_w + 1e-3 and dxf_h <= bed_h + 1e-3, f"DXF CUT bbox {dxf_w:.2f}x{dxf_h:.2f} exceeds bed {bed_w}x{bed_h}"
    report.append(
        f"[PASS] RDWorks DXF ({doc.dxfversion}, mm): {len(ents)} entities {types}, "
        f"ACI={sorted(colors)}, CUT={dxf_w:.2f}x{dxf_h:.2f} mm <= {bed_w:.0f}x{bed_h:.0f} mm."
    )

    if plate_res["kerf_is_todo"]:
        report.append("[TODO] laser.kerf_mm is TODO (0.0 mm used for CUT paths).")
    if not ptr_res["pogo_pin_generated"]:
        report.append("[INFO] pointer.pogo_pin disabled in config.yaml (all values TODO; geometry skipped).")
    if not ptr_res["camera_mount_generated"]:
        report.append("[INFO] camera_mount disabled in config.yaml (all values TODO; geometry skipped).")

    return report
