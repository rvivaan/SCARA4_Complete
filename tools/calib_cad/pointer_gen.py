"""
Pointer End Effector CAD Generator (Part B):
Generates pointer.step, pointer.stl, pointer_drawing.png/pdf, and tip_params.csv.
Skips disabled pogo_pin and camera_mount variants cleanly when enabled: false.
All dimensions come from config.yaml.
"""

from __future__ import annotations

import csv
import math
from pathlib import Path
from typing import Dict

import cadquery as cq
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon as MplPolygon, Rectangle
import numpy as np


def compute_tip_kinematics(cfg: dict) -> dict:
    """Compute nominal tip Z at home, contact Z-joint value, and limit margin."""
    rob = cfg["robot"]
    pt = cfg["pointer"]
    j3_bot = float(rob["j3_coupler_bottom_z_home_mm"])
    p_tip = float(pt["clamp"]["protrusion_below_j3_mm"])
    tip_z_home = j3_bot - p_tip

    table_z = float(rob["tabletop_z_mm"])
    plate_t = float(cfg["laser"]["thickness_mm"])
    plate_top_z = table_z + plate_t
    z_contact = plate_top_z - tip_z_home
    z_min, z_max = [float(v) for v in rob["limits_rel_home"]["z_mm"]]
    z_margin = z_contact - z_min

    bit_len = float(pt["vbit"]["overall_length_mm"])
    z_stop_local = -(p_tip - bit_len)

    return {
        "j3_coupler_bottom_z_home_mm": j3_bot,
        "protrusion_below_j3_mm": p_tip,
        "tip_z_home_mm": tip_z_home,
        "tabletop_z_mm": table_z,
        "plate_thickness_mm": plate_t,
        "plate_top_z_mm": plate_top_z,
        "z_joint_contact_mm": z_contact,
        "z_lower_limit_mm": z_min,
        "z_upper_limit_mm": z_max,
        "z_contact_margin_mm": z_margin,
        "z_stop_local_mm": z_stop_local,
        "bit_shank_engagement_mm": z_stop_local - float(pt["clamp"]["boss_bottom_z_mm"]),
    }


def _build_pointer_solid(cfg: dict) -> cq.Workplane:
    """
    Build the rigid PETG pointer bracket in J3 coupler frame:
      Z = 0 at bottom mating face of J3 Coupler, +Z up into bore, -Z down toward tip.
    """
    pt = cfg["pointer"]
    j3 = pt["j3_interface"]
    vb = pt["vbit"]
    cl = pt["clamp"]
    ss = cl["set_screws"]

    pilot_r = 0.5 * (float(j3["j3_bore_d_mm"]) - float(j3["pilot_clearance_mm"]))
    pilot_h = float(j3["pilot_height_mm"])
    pilot_ch = float(j3["pilot_chamfer_mm"])

    flange_r = 0.5 * float(j3["flange_od_mm"])
    flange_t = float(j3["flange_thickness_mm"])

    cone_top_r = 0.5 * float(cl["cone_top_od_mm"])
    boss_r = 0.5 * float(cl["boss_od_mm"])
    cone_bot_z = float(cl["cone_bottom_z_mm"])
    boss_bot_z = float(cl["boss_bottom_z_mm"])

    # 1. Axisymmetric body revolved around +Z
    profile = [
        (0.0, pilot_h),
        (pilot_r - pilot_ch, pilot_h),
        (pilot_r, pilot_h - pilot_ch),
        (pilot_r, 0.0),
        (flange_r, 0.0),
        (flange_r, -flange_t),
        (cone_top_r, -flange_t),
        (boss_r, cone_bot_z),
        (boss_r, boss_bot_z),
        (0.0, boss_bot_z),
    ]
    body = (
        cq.Workplane("XZ")
        .polyline(profile)
        .close()
        .revolve(360.0, (0, 0, 0), (0, 1, 0))
    )
    # Note: in Workplane("XZ"), local X -> global X, local Y -> global Z, revolve axis (0,1,0) is local Y = global Z.

    # 2. 4x M4 bolt clearance holes through flange (from Z=0 down to Z=-flange_t)
    bcd_r = 0.5 * float(j3["bolt_circle_d_mm"])
    bolt_r = 0.5 * float(j3["bolt_hole_d_mm"])
    bolt_pts = [
        (bcd_r * math.cos(math.radians(a)), bcd_r * math.sin(math.radians(a)))
        for a in j3["bolt_angles_deg"]
    ]
    body = (
        body.faces(">Z[-2]")  # Z = 0 mating face (below top of pilot)
        .workplane()
        .pushPoints(bolt_pts)
        .circle(bolt_r)
        .cutBlind(-flange_t - 1.0)
    )

    # 3. Coaxial FDM-clearance bore from bottom (Z = boss_bot_z) up to depth stop (Z = z_stop)
    p_tip = float(cl["protrusion_below_j3_mm"])
    bit_len = float(vb["overall_length_mm"])
    z_stop = -(p_tip - bit_len)
    bore_d = _get_bore_d_mm(cfg)
    bore_r = 0.5 * bore_d
    bore_depth = z_stop - boss_bot_z

    body = (
        body.faces("<Z")
        .workplane()
        .circle(bore_r)
        .cutBlind(-bore_depth)
    )

    # 4. Coaxial knockout hole from top (Z = pilot_h) down to stop (Z = z_stop)
    ko_r = 0.5 * float(cl["knockout_hole_d_mm"])
    ko_depth = pilot_h - z_stop + 0.5
    body = (
        body.faces(">Z")
        .workplane()
        .circle(ko_r)
        .cutBlind(-ko_depth)
    )

    # 5. Short side ejection slot above the depth stop along -X (180 deg, away from 0/90 deg set screws)
    slot_w = float(cl["ejection_slot_width_mm"])
    sz0, sz1 = [float(v) for v in cl["ejection_slot_z_range_mm"]]
    slot_h = sz1 - sz0
    slot_cz = 0.5 * (sz0 + sz1)
    slot_len = cone_top_r + 5.0
    slot_cutter = (
        cq.Workplane("XY")
        .workplane(offset=slot_cz)
        .center(-0.5 * slot_len, 0.0)
        .rect(slot_len, slot_w)
        .extrude(slot_h, both=True)
    )
    # extrude both=True doubles height, so use height/2 centered or exact offset:
    slot_cutter = (
        cq.Workplane("XY")
        .workplane(offset=sz0)
        .center(-0.5 * slot_len, 0.0)
        .rect(slot_len, slot_w)
        .extrude(slot_h)
    )
    body = body.cut(slot_cutter)

    # 6. Two orthogonal M3 set screws (at 0 deg and 90 deg, z = ss["z_mm"]) + drop-in nut traps
    ss_z = float(ss["z_mm"])
    ss_r = 0.5 * float(ss["clearance_hole_d_mm"])
    nt_af = float(ss["nut_trap_af_mm"])
    nt_th = float(ss["nut_trap_thickness_mm"])
    nt_rad = float(ss["nut_trap_radius_mm"])
    nt_top_z = ss_z + 0.5 * nt_af + 0.2
    nt_height = nt_top_z - boss_bot_z + 0.5  # drop-in slot open from bottom face Z = boss_bot_z

    for ang_deg in ss["angles_deg"]:
        rad = math.radians(float(ang_deg))
        # Radial M3 screw clearance hole along direction (cos, sin) from outer surface to center bore
        hole_cyl = (
            cq.Workplane("YZ")
            .workplane(offset=0.0)
            .center(0.0, ss_z)
            .circle(ss_r)
            .extrude(boss_r + 2.0)
            .rotate((0, 0, 0), (0, 0, 1), float(ang_deg))
        )
        body = body.cut(hole_cyl)

        # Nut trap pocket centered at x = nt_rad, tangential width = nt_af, radial thickness = nt_th
        nut_pocket = (
            cq.Workplane("XY")
            .workplane(offset=boss_bot_z - 0.5)
            .center(nt_rad, 0.0)
            .rect(nt_th, nt_af)
            .extrude(nt_height)
            .rotate((0, 0, 0), (0, 0, 1), float(ang_deg))
        )
        body = body.cut(nut_pocket)

    return body


def _get_bore_d_mm(cfg: dict) -> float:
    """Resolve pointer bore diameter [mm]: explicit clamp.bore_d_mm or shank_d + fdm_clearance."""
    vb = cfg["pointer"]["vbit"]
    cl = cfg["pointer"]["clamp"]
    if "bore_d_mm" in cl:
        return float(cl["bore_d_mm"])
    return float(vb["shank_d_mm"]) + float(cl["fdm_clearance_mm"])


def _measure_bore_axis_offset(solid: cq.Workplane, cfg: dict) -> float:
    """Find the pointer bore cylindrical face and measure its XY axis offset from J3 (0, 0)."""
    target_r = 0.5 * _get_bore_d_mm(cfg)

    best_err = float("inf")
    best_offset = float("nan")
    for f in solid.faces("%Cylinder").vals():
        # OCCT cylinder axis/radius via BRepAdaptor_Surface
        from OCP.BRepAdaptor import BRepAdaptor_Surface
        surf = BRepAdaptor_Surface(f.wrapped)
        cyl = surf.Cylinder()
        r = cyl.Radius()
        loc = cyl.Location()
        axis_dir = cyl.Axis().Direction()
        if abs(axis_dir.Z()) > 0.99 and abs(r - target_r) < 0.05:
            err = abs(r - target_r)
            if err < best_err:
                best_err = err
                best_offset = math.hypot(loc.X(), loc.Y())
    if best_err == float("inf"):
        raise RuntimeError("Could not locate reamed bore cylinder face in CadQuery solid.")
    return float(best_offset)


def _draw_engineering_drawing(
    out_png: Path,
    out_pdf: Path,
    tip_kin: dict,
    bore_offset_mm: float,
    cfg: dict,
) -> None:
    pt = cfg["pointer"]
    j3 = pt["j3_interface"]
    vb = pt["vbit"]
    cl = pt["clamp"]
    ss = cl["set_screws"]

    pilot_r = 0.5 * (float(j3["j3_bore_d_mm"]) - float(j3["pilot_clearance_mm"]))
    pilot_h = float(j3["pilot_height_mm"])
    flange_r = 0.5 * float(j3["flange_od_mm"])
    flange_t = float(j3["flange_thickness_mm"])
    cone_top_r = 0.5 * float(cl["cone_top_od_mm"])
    boss_r = 0.5 * float(cl["boss_od_mm"])
    cone_bot_z = float(cl["cone_bottom_z_mm"])
    boss_bot_z = float(cl["boss_bottom_z_mm"])
    p_tip = float(cl["protrusion_below_j3_mm"])
    z_stop = tip_kin["z_stop_local_mm"]
    bore_d = _get_bore_d_mm(cfg)
    bore_r = 0.5 * bore_d
    ko_r = 0.5 * float(cl["knockout_hole_d_mm"])
    vb_d = float(vb["shank_d_mm"])
    vb_r = 0.5 * vb_d
    clr_d = bore_d - vb_d
    tol_p = float(vb.get("cnc_tol_plus_mm", 0.0))
    tol_m = float(vb.get("cnc_tol_minus_mm", 0.02))
    taper_h = (vb_r - 0.5 * float(vb["tip_flat_mm"])) / math.tan(math.radians(0.5 * float(vb["included_angle_deg"])))

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 6.8), dpi=220)

    # --- Left View: Cross-Section through XZ Plane ---
    # Right half & left half section polygon (cut around bore/knockout)
    for sign in [1.0, -1.0]:
        poly = [
            (sign * ko_r, pilot_h),
            (sign * pilot_r, pilot_h),
            (sign * pilot_r, 0.0),
            (sign * flange_r, 0.0),
            (sign * flange_r, -flange_t),
            (sign * cone_top_r, -flange_t),
            (sign * boss_r, cone_bot_z),
            (sign * boss_r, boss_bot_z),
            (sign * bore_r, boss_bot_z),
            (sign * bore_r, z_stop),
            (sign * ko_r, z_stop),
        ]
        ax1.add_patch(MplPolygon(poly, closed=True, facecolor="#dce6f2", edgecolor="black", linewidth=1.2, hatch="///"))

    # Ejection slot on left (-X)
    sz0, sz1 = [float(v) for v in cl["ejection_slot_z_range_mm"]]
    ax1.add_patch(Rectangle((-cone_top_r, sz0), cone_top_r - ko_r, sz1 - sz0, facecolor="white", edgecolor="blue", linestyle="--", linewidth=0.9, label="Side ejection slot"))

    # Set screw hole + nut trap on right (+X)
    ss_z = float(ss["z_mm"])
    ss_r = 0.5 * float(ss["clearance_hole_d_mm"])
    nt_r = float(ss["nut_trap_radius_mm"])
    nt_th = float(ss["nut_trap_thickness_mm"])
    nt_af = float(ss["nut_trap_af_mm"])
    ax1.add_patch(Rectangle((bore_r, ss_z - ss_r), boss_r - bore_r, 2 * ss_r, facecolor="white", edgecolor="darkgreen", linestyle="--", linewidth=0.9, label="M3 set screw & nut trap"))
    ax1.add_patch(Rectangle((nt_r - 0.5 * nt_th, boss_bot_z), nt_th, (ss_z + 0.5 * nt_af + 0.2) - boss_bot_z, facecolor="white", edgecolor="darkgreen", linewidth=0.9))

    # Seated V-bit outline (dashed)
    vbit_poly = [
        (-vb_r, z_stop), (vb_r, z_stop),
        (vb_r, -p_tip + taper_h),
        (0.5 * float(vb["tip_flat_mm"]), -p_tip),
        (-0.5 * float(vb["tip_flat_mm"]), -p_tip),
        (-vb_r, -p_tip + taper_h),
    ]
    ax1.add_patch(MplPolygon(vbit_poly, closed=True, facecolor="#ffe5cc", edgecolor="#cc5500", linestyle="-.", linewidth=1.2, alpha=0.7, label=f"CNC V-bit Ø{vb_d:.2f} (+{tol_p:.2f}/-{tol_m:.2f}) L={vb['overall_length_mm']}mm"))

    # J3 Axis centerline
    ax1.plot([0, 0], [-p_tip - 8, pilot_h + 8], color="red", linestyle="-.", linewidth=1.0, label="J3 Axis (X=0, Y=0)")
    ax1.axhline(0.0, color="gray", linestyle=":", linewidth=0.8)
    ax1.text(flange_r + 2, 0.0, f"Z=0 (J3 Coupler Bottom)\nZ_world = +{tip_kin['j3_coupler_bottom_z_home_mm']:.3f} mm", fontsize=7.5, va="center")
    ax1.annotate(
        f"Tip Z = -{p_tip:.1f} mm local\n(Z_world = +{tip_kin['tip_z_home_mm']:.3f} mm at Z_joint=0)\nContact at Z_joint = {tip_kin['z_joint_contact_mm']:.2f} mm",
        xy=(0.0, -p_tip),
        xytext=(-4.0, -p_tip - 4.0),
        fontsize=7.5,
        ha="right",
        va="top",
        color="#990000",
        arrowprops=dict(arrowstyle="->", color="#990000", lw=0.9),
    )

    # Dimension callouts
    ax1.annotate("", xy=(-pilot_r, pilot_h + 4), xytext=(pilot_r, pilot_h + 4), arrowprops=dict(arrowstyle="<->", lw=0.9))
    ax1.text(0, pilot_h + 5.2, f"Pilot Ø{2*pilot_r:.2f} mm\n(in J3 Ø{j3['j3_bore_d_mm']} bore)", fontsize=7.5, ha="center", va="bottom")

    ax1.annotate("", xy=(-flange_r - 7, 0), xytext=(-flange_r - 7, -p_tip), arrowprops=dict(arrowstyle="<->", lw=1.0, color="navy"))
    ax1.text(-flange_r - 9, -0.5 * p_tip, f"P_tip =\n{p_tip:.1f} mm", fontsize=8, ha="right", va="center", color="navy")

    ax1.text(boss_r + 2, z_stop, f"Hard stop Z={z_stop:.1f} mm", fontsize=7.5, va="center")
    ax1.text(boss_r + 2, 0.5 * (boss_bot_z + z_stop), f"FDM PETG Bore Ø{bore_d:.3f} mm\n(+{clr_d:.2f} mm clr over Ø{vb_d:.2f} CNC bit)", fontsize=7.5, va="center")

    ax1.set_aspect("equal")
    ax1.set_xlim(-64, 92)
    ax1.set_ylim(-p_tip - 22, pilot_h + 18)
    ax1.set_xlabel("X [mm]")
    ax1.set_ylabel("Z relative to J3 Coupler Bottom [mm]")
    ax1.set_title("Section View (XZ Plane) — J3 Coaxial Pointer Bracket")
    ax1.legend(loc="lower right", fontsize=7.2)
    ax1.grid(True, linestyle=":", alpha=0.35)

    # --- Right View: Bottom View (XY Plane) ---
    ax2.add_patch(Circle((0, 0), flange_r, facecolor="#dce6f2", edgecolor="black", linewidth=1.2, label=f"Flange OD Ø{j3['flange_od_mm']} mm"))
    ax2.add_patch(Circle((0, 0), cone_top_r, fill=False, edgecolor="gray", linestyle="--", linewidth=0.9))
    ax2.add_patch(Circle((0, 0), boss_r, facecolor="#eef3fa", edgecolor="black", linewidth=1.0, label=f"Clamp Boss Ø{cl['boss_od_mm']} mm"))
    ax2.add_patch(Circle((0, 0), pilot_r, fill=False, edgecolor="blue", linestyle=":", linewidth=1.0, label=f"Coaxial Pilot Ø{2*pilot_r:.2f} mm"))
    ax2.add_patch(Circle((0, 0), bore_r, facecolor="white", edgecolor="red", linewidth=1.2, label=f"FDM Bore Ø{bore_d:.3f} mm (V-bit Ø{vb_d:.2f})"))

    bcd_r = 0.5 * float(j3["bolt_circle_d_mm"])
    bolt_r = 0.5 * float(j3["bolt_hole_d_mm"])
    ax2.add_patch(Circle((0, 0), bcd_r, fill=False, edgecolor="green", linestyle="-.", linewidth=0.8, label=f"BCD Ø{j3['bolt_circle_d_mm']} mm (4x Ø{j3['bolt_hole_d_mm']})"))
    for ang in j3["bolt_angles_deg"]:
        bx = bcd_r * math.cos(math.radians(float(ang)))
        by = bcd_r * math.sin(math.radians(float(ang)))
        ax2.add_patch(Circle((bx, by), bolt_r, facecolor="white", edgecolor="black", linewidth=1.0))

    # M3 set screws at 0 deg and 90 deg
    for ang in ss["angles_deg"]:
        ra = math.radians(float(ang))
        ax2.plot([bore_r * math.cos(ra), (boss_r + 6) * math.cos(ra)], [bore_r * math.sin(ra), (boss_r + 6) * math.sin(ra)], color="darkgreen", linewidth=1.4)
        ax2.text((boss_r + 8) * math.cos(ra), (boss_r + 8) * math.sin(ra), f"M3 @ {ang:.0f}°", fontsize=7.5, color="darkgreen", ha="center", va="center")

    ax2.scatter([0], [0], c="red", marker="+", s=90, zorder=6)
    ax2.text(0, -flange_r - 7, f"Modelled Tip / Bore Offset from J3 Axis = {bore_offset_mm:.4f} mm", fontsize=8.5, ha="center", color="darkred", fontweight="bold")
    ax2.set_aspect("equal")
    ax2.set_xlim(-50, 50)
    ax2.set_ylim(-52, 50)
    ax2.set_xlabel("X [mm]")
    ax2.set_ylabel("Y [mm]")
    ax2.set_title("Axial View (XY Plane) — Interface & Set Screws")
    ax2.legend(loc="upper right", fontsize=7.0)
    ax2.grid(True, linestyle=":", alpha=0.35)

    fig.tight_layout()
    fig.savefig(str(out_png))
    fig.savefig(str(out_pdf))
    plt.close(fig)


def generate_pointer(cfg: dict, out_dir: Path) -> dict:
    """Build rigid PETG pointer CAD, export STEP/STL, drawing, and tip_params.csv."""
    tip_kin = compute_tip_kinematics(cfg)
    solid = _build_pointer_solid(cfg)
    bore_offset_mm = _measure_bore_axis_offset(solid, cfg)

    cq.exporters.export(solid, str(out_dir / "pointer.step"))
    cq.exporters.export(solid, str(out_dir / "pointer.stl"))

    _draw_engineering_drawing(
        out_dir / "pointer_drawing.png",
        out_dir / "pointer_drawing.pdf",
        tip_kin,
        bore_offset_mm,
        cfg,
    )

    # Save tip_params.csv for MATLAB (R.tipZ)
    with open(out_dir / "tip_params.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["parameter", "value_mm", "description"])
        w.writerow(["j3_coupler_bottom_z_home_mm", f"{tip_kin['j3_coupler_bottom_z_home_mm']:.3f}", "J3 coupler bottom face World Z at Z_joint = 0"])
        w.writerow(["protrusion_below_j3_mm", f"{tip_kin['protrusion_below_j3_mm']:.3f}", "Configured pointer tip protrusion P_tip below J3 coupler bottom"])
        w.writerow(["tip_z_home_mm", f"{tip_kin['tip_z_home_mm']:.3f}", "Pointer tip World Z at Z_joint = 0 (use for R.tipZ)"])
        w.writerow(["tabletop_z_mm", f"{tip_kin['tabletop_z_mm']:.3f}", "Tabletop World Z (Base_Base bottom)"])
        w.writerow(["plate_thickness_mm", f"{tip_kin['plate_thickness_mm']:.3f}", "Cast acrylic calibration plate thickness"])
        w.writerow(["plate_top_z_mm", f"{tip_kin['plate_top_z_mm']:.3f}", "Calibration plate top surface World Z"])
        w.writerow(["z_joint_contact_mm", f"{tip_kin['z_joint_contact_mm']:.3f}", "Z-joint travel required for pointer tip to touch plate top surface"])
        w.writerow(["z_lower_limit_mm", f"{tip_kin['z_lower_limit_mm']:.3f}", "Assumed lower Z-joint limit relative to home"])
        w.writerow(["z_contact_margin_mm", f"{tip_kin['z_contact_margin_mm']:.3f}", "Margin above lower Z-joint limit at plate contact"])
        w.writerow(["tip_offset_from_j3_axis_mm", f"{bore_offset_mm:.6f}", "Modelled XY concentricity offset of pointer bore vs J3 axis"])
        vb_d = float(cfg["pointer"]["vbit"]["shank_d_mm"])
        bore_d = _get_bore_d_mm(cfg)
        w.writerow(["vbit_shank_d_mm", f"{vb_d:.3f}", "CNC-turned V-bit shank outer diameter (+0.000/-0.020 mm tol)"])
        w.writerow(["pointer_bore_d_mm", f"{bore_d:.3f}", "FDM PETG pointer bore CAD diameter (no reaming needed)"])
        w.writerow(["cad_diametral_clearance_mm", f"{bore_d - vb_d:.3f}", "CAD diametral clearance between pointer bore and V-bit shank"])

    # Note disabled variants cleanly
    pogo_enabled = bool(cfg["pointer"]["pogo_pin"].get("enabled", False))
    cam_enabled = bool(cfg["camera_mount"].get("enabled", False))

    return {
        "tip_kin": tip_kin,
        "bore_offset_mm": bore_offset_mm,
        "pogo_pin_generated": pogo_enabled,
        "camera_mount_generated": cam_enabled,
    }
