"""
Export 3D STEP files of the calibration base plate (`calib_plate_3d.step`) and
carbide V-bit (`vbit.step`) for direct insertion into the SolidWorks assembly.
All dimensions come from config.yaml.
"""

from __future__ import annotations

import csv
import math
from pathlib import Path
import cadquery as cq
import yaml

from kinematics import (
    base_contour_points,
    compute_plate_features,
    rounded_rect_points,
    sample_reachable_region,
)


def build_calib_plate_3d(cfg: dict) -> cq.Workplane:
    """
    Build the 5 mm cast acrylic calibration plate in exact World coordinates:
      Z from tabletop_z_mm (-35.0) to tabletop_z_mm + thickness_mm (-30.0),
      with rounded-corner outer outline, Base_Base + cutout clearance hole,
      and two locating dowel holes.
    """
    reach = sample_reachable_region(cfg)
    pb = reach["plate_bounds"]
    feats = compute_plate_features(pb, cfg)

    z0 = float(cfg["robot"]["tabletop_z_mm"])
    thickness = float(cfg["laser"]["thickness_mm"])
    r_corner = float(cfg["plate"]["corner_radius_mm"])
    dowel_r = 0.5 * float(cfg["plate"]["dowel_pins"]["diameter_mm"])

    outer_pts = [tuple(p) for p in rounded_rect_points(pb["xmin"], pb["xmax"], pb["ymin"], pb["ymax"], r_corner, n_arc=16)]
    plate = (
        cq.Workplane("XY")
        .workplane(offset=z0)
        .polyline(outer_pts)
        .close()
        .extrude(thickness)
    )

    cutout_pts = [tuple(p) for p in feats["base_cutout_poly"]]
    cutout_solid = (
        cq.Workplane("XY")
        .workplane(offset=z0 - 1.0)
        .polyline(cutout_pts)
        .close()
        .extrude(thickness + 2.0)
    )
    plate = plate.cut(cutout_solid)

    for dx_p, dy_p in feats["dowels"]:
        dowel_cyl = (
            cq.Workplane("XY")
            .workplane(offset=z0 - 1.0)
            .center(dx_p, dy_p)
            .circle(dowel_r)
            .extrude(thickness + 2.0)
        )
        plate = plate.cut(dowel_cyl)

    return plate


def build_vbit_3d(cfg: dict) -> cq.Workplane:
    """
    Build the carbide engraving V-bit in the exact same local frame as pointer.step:
      J3 axis = (0, 0), Z = 0 at J3 Coupler bottom mating face, +Z up, -Z down.
      Top of shank at Z = -(protrusion - overall_length), tip at Z = -protrusion.
    """
    vb = cfg["pointer"]["vbit"]
    cl = cfg["pointer"]["clamp"]

    p_tip = float(cl["protrusion_below_j3_mm"])
    bit_len = float(vb["overall_length_mm"])
    shank_r = 0.5 * float(vb["shank_d_mm"])
    tip_r = 0.5 * float(vb["tip_flat_mm"])
    half_ang = math.radians(0.5 * float(vb["included_angle_deg"]))

    z_stop = -(p_tip - bit_len)
    z_tip = -p_tip
    taper_h = (shank_r - tip_r) / math.tan(half_ang)
    z_taper_start = z_tip + taper_h

    profile = [
        (0.0, z_stop),
        (shank_r, z_stop),
        (shank_r, z_taper_start),
        (tip_r, z_tip),
        (0.0, z_tip),
    ]
    vbit = (
        cq.Workplane("XZ")
        .polyline(profile)
        .close()
        .revolve(360.0, (0, 0, 0), (0, 1, 0))
    )
    return vbit


def _collect_etch_groups(
    cfg: dict, points_csv: Path, z_bottom: float, height: float
) -> tuple[list, list]:
    """
    Collect mutually-disjoint laser-etch solid groups spanning [z_bottom, z_bottom + height]:
      - primary_solids: 200 dots + 200 target rings + fused SCALE 250.000 + 3 fused '+' fiducials
      - vial_solids: 3x3 vial rack annular rings (separated so any dot/ring crossing a vial circle
        never causes tool-vs-tool parity artifacts during OCCT boolean cut)
    """
    reach = sample_reachable_region(cfg)
    feats = compute_plate_features(reach["plate_bounds"], cfg)

    pl = cfg["plate"]
    viz = pl["cad_viz"]

    r_dot = 0.5 * float(pl["dots"]["dot_diameter_mm"])
    r_ring_od = 0.5 * float(pl["dots"]["ring_diameter_mm"])
    r_ring_id = r_ring_od - float(viz["ring_wall_mm"])

    r_vial_od = 0.5 * float(pl["vial_rack"]["vial_diameter_mm"])
    r_vial_id = r_vial_od - float(viz["vial_wall_mm"])

    fid_len = float(pl["fiducials"]["size_mm"])
    fid_w = float(viz["fiducial_line_width_mm"])
    scale_w = float(viz["scale_bar_width_mm"])

    primary_solids = []

    with open(points_csv, "r", encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            x = float(row["x_world_mm"])
            y = float(row["y_world_mm"])
            primary_solids.append(cq.Solid.makeCylinder(r_dot, height, cq.Vector(x, y, z_bottom)))
            ring = (
                cq.Workplane("XY")
                .workplane(offset=z_bottom)
                .center(x, y)
                .circle(r_ring_od)
                .circle(r_ring_id)
                .extrude(height)
                .val()
            )
            primary_solids.append(ring)

    # SCALE 250.000 dots + connecting bar (fused so ends never self-intersect in Compound)
    (sx0, sy0), (sx1, sy1) = feats["scale_pts"]
    sc_d0 = cq.Solid.makeCylinder(r_dot, height, cq.Vector(sx0, sy0, z_bottom))
    sc_d1 = cq.Solid.makeCylinder(r_dot, height, cq.Vector(sx1, sy1, z_bottom))
    sc_bar = cq.Solid.makeBox(
        abs(sx1 - sx0),
        scale_w,
        height,
        cq.Vector(min(sx0, sx1), feats["scale_y"] - 0.5 * scale_w, z_bottom),
    )
    primary_solids.append(sc_bar.fuse(sc_d0).fuse(sc_d1))

    # Corner crosshair fiducials (fused '+' solids so horizontal/vertical bars never self-intersect)
    for _, (fx, fy) in feats["fiducials"]:
        hbar = cq.Solid.makeBox(
            fid_len,
            fid_w,
            height,
            cq.Vector(fx - 0.5 * fid_len, fy - 0.5 * fid_w, z_bottom),
        )
        vbar = cq.Solid.makeBox(
            fid_w,
            fid_len,
            height,
            cq.Vector(fx - 0.5 * fid_w, fy - 0.5 * fid_len, z_bottom),
        )
        primary_solids.append(hbar.fuse(vbar))

    # 3x3 vial rack outlines
    vial_solids = []
    if pl["vial_rack"].get("enabled", True):
        for vx, vy in feats["vials"]:
            vring = (
                cq.Workplane("XY")
                .workplane(offset=z_bottom)
                .center(vx, vy)
                .circle(r_vial_od)
                .circle(r_vial_id)
                .extrude(height)
                .val()
            )
            vial_solids.append(vring)

    return primary_solids, vial_solids


def build_calib_dots_3d(cfg: dict, points_csv: Path) -> tuple[cq.Compound, int]:
    """Build raised 3D compound of all etched calibration markings on top of the acrylic plate."""
    z_top = float(cfg["robot"]["tabletop_z_mm"]) + float(cfg["laser"]["thickness_mm"])
    etch_h = float(cfg["plate"]["cad_viz"]["etch_height_mm"])
    primary, vials = _collect_etch_groups(cfg, points_csv, z_bottom=z_top, height=etch_h)
    solids = primary + vials
    return cq.Compound.makeCompound(solids), len(solids)


def build_calib_plate_etched_3d(cfg: dict, points_csv: Path) -> cq.Workplane:
    """
    Build the 5 mm cast acrylic calibration plate with shallow laser-etched pockets/grooves
    cut directly into the top surface (Z = z_top - etch_h to z_top) as ONE single manifold solid.
    """
    plate = build_calib_plate_3d(cfg)
    z_top = float(cfg["robot"]["tabletop_z_mm"]) + float(cfg["laser"]["thickness_mm"])
    etch_h = float(cfg["plate"]["cad_viz"]["etch_height_mm"])

    # Extend tool solids 0.50 mm above z_top so faces are never coplanar during OCCT boolean cut
    primary, vials = _collect_etch_groups(
        cfg, points_csv, z_bottom=z_top - etch_h, height=etch_h + 0.50
    )

    etched_shape = plate.val().cut(cq.Compound.makeCompound(primary))
    if vials:
        etched_shape = etched_shape.cut(cq.Compound.makeCompound(vials))
    n_solids = len(etched_shape.Solids())
    assert n_solids == 1, f"Expected 1 manifold solid after etch cut, got {n_solids}"
    return cq.Workplane("XY").newObject([etched_shape])


def main() -> None:
    root_dir = Path(__file__).resolve().parent
    cfg_path = root_dir / "config.yaml"
    out_dir = root_dir.parents[1] / "cad" / "calibration_fixtures"
    out_dir.mkdir(parents=True, exist_ok=True)

    with open(cfg_path, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    plate = build_calib_plate_3d(cfg)
    plate_step = out_dir / "calib_plate_3d.step"
    cq.exporters.export(plate, str(plate_step))

    vbit = build_vbit_3d(cfg)
    vbit_step = out_dir / "vbit.step"
    cq.exporters.export(vbit, str(vbit_step))

    dots_compound, n_solids = build_calib_dots_3d(cfg, out_dir / "points.csv")
    dots_step = out_dir / "calib_dots_3d.step"
    cq.exporters.export(dots_compound, str(dots_step))

    etched_plate = build_calib_plate_etched_3d(cfg, out_dir / "points.csv")
    etched_step = out_dir / "calib_plate_3d_etched.step"
    cq.exporters.export(etched_plate, str(etched_step))

    print(f"Exported {plate_step} ({plate_step.stat().st_size} bytes)")
    print(f"Exported {vbit_step} ({vbit_step.stat().st_size} bytes)")
    print(f"Exported {dots_step} ({n_solids} solids, {dots_step.stat().st_size} bytes)")
    print(f"Exported {etched_step} ({len(etched_plate.solids().vals())} solid, {etched_step.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
