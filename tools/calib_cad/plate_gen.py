"""
Calibration Plate CAD Generator (Part A):
Produces plate.dxf, plate.svg, plate_preview.png, reach_check.png, and points.csv.
All dimensions come from config.yaml.
"""

from __future__ import annotations

import csv
import math
from pathlib import Path
from typing import Dict, List, Tuple

import ezdxf
from ezdxf.enums import TextEntityAlignment
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.patches import Circle, Polygon as MplPolygon, Rectangle
from matplotlib.textpath import TextPath
import numpy as np

from kinematics import (
    base_contour_points,
    check_vial_rack,
    compute_plate_features,
    filter_valid_dots,
    ik_planar_vec,
    rounded_rect_points,
    sample_reachable_region,
    signed_distance_to_polygon,
)


def _use_crosshair(cfg: dict) -> bool:
    """True when calibration/scale points are etched as crosshairs instead of filled dots + rings."""
    return str(cfg["plate"]["dots"].get("marker_style", "dot")).strip().lower() == "crosshair"


def marker_radius_mm(cfg: dict) -> float:
    """Outer radius of a point marker (crosshair half-length, or ring radius for dot style)."""
    dcfg = cfg["plate"]["dots"]
    if _use_crosshair(cfg):
        return 0.5 * float(dcfg["crosshair_size_mm"])
    return 0.5 * float(dcfg["ring_diameter_mm"])


def _get_kerf_mm(cfg: dict) -> Tuple[float, bool]:
    raw = cfg["laser"]["kerf_mm"]
    if isinstance(raw, str) and raw.strip().upper() == "TODO":
        return 0.0, True
    if raw is None:
        return 0.0, True
    return float(raw), False


def _select_200_points(
    valid_pts: np.ndarray,
    valid_bnd_pts: np.ndarray,
    cfg: dict,
) -> Tuple[np.ndarray, np.ndarray]:
    """
    Select N_train + N_test evenly distributed points (default 150 + 50) with
    minimum pairwise spacing >= min_spacing_mm, explicitly covering the outer
    workspace boundary and both J1 limits, and interleaving train/test points.
    Returns (train_pts (N_train, 2), test_pts (N_test, 2)).
    """
    pl_dots = cfg["plate"]["dots"]
    n_train = int(pl_dots["n_train"])
    n_test = int(pl_dots["n_test"])
    n_total = n_train + n_test
    min_sp = float(pl_dots["min_spacing_mm"])
    seed = int(pl_dots["seed"])
    j1x, j1y = [float(v) for v in cfg["robot"]["j1_xy_mm"]]

    # Combine boundary points first, then interior grid, deduplicating close candidates
    all_cands = np.vstack([valid_bnd_pts, valid_pts]) if len(valid_bnd_pts) > 0 else valid_pts

    # Start farthest-point sampling from an outer boundary extreme point (min J1 angle side)
    if len(valid_bnd_pts) > 0:
        ang_bnd = np.arctan2(valid_bnd_pts[:, 1] - j1y, valid_bnd_pts[:, 0] - j1x)
        seed_idx = int(np.argmin(ang_bnd))
        first_pt = valid_bnd_pts[seed_idx]
    else:
        rng = np.random.default_rng(seed)
        first_pt = all_cands[int(rng.integers(0, len(all_cands)))]

    selected = [first_pt]
    d2_min = np.sum((all_cands - first_pt) ** 2, axis=1)

    for _ in range(n_total - 1):
        idx = int(np.argmax(d2_min))
        best_dist = math.sqrt(float(d2_min[idx]))
        if best_dist < min_sp:
            raise RuntimeError(
                f"Cannot place {n_total} points with min spacing {min_sp} mm "
                f"(max available spacing dropped to {best_dist:.2f} mm at point {len(selected)+1})."
            )
        pt = all_cands[idx]
        selected.append(pt)
        new_d2 = np.sum((all_cands - pt) ** 2, axis=1)
        d2_min = np.minimum(d2_min, new_d2)

    pts = np.asarray(selected, dtype=float)

    # Interleave 50 test points evenly across the entire 200-point set using
    # farthest-point selection inside `pts` (guarantees uniform interleaved coverage!)
    # Start test seed at second point (near opposite extreme)
    test_mask = np.zeros(n_total, dtype=bool)
    t_seed = 1
    test_mask[t_seed] = True
    td2 = np.sum((pts - pts[t_seed]) ** 2, axis=1)
    td2[test_mask] = -1.0
    for _ in range(n_test - 1):
        idx = int(np.argmax(td2))
        test_mask[idx] = True
        new_d2 = np.sum((pts - pts[idx]) ** 2, axis=1)
        td2 = np.minimum(td2, new_d2)
        td2[test_mask] = -1.0

    train_pts = pts[~test_mask]
    test_pts = pts[test_mask]

    # Sort train and test by polar angle around J1, then radius, so IDs T001..T150 & V001..V050
    # follow an intuitive sweep across the plate
    def _sort_polar(arr: np.ndarray) -> np.ndarray:
        ang = np.degrees(np.arctan2(arr[:, 1] - j1y, arr[:, 0] - j1x))
        rad = np.hypot(arr[:, 0] - j1x, arr[:, 1] - j1y)
        order = np.lexsort((rad, np.round(ang / 5.0)))
        return arr[order]

    return _sort_polar(train_pts), _sort_polar(test_pts)


def _rect_circle_clearance(box: Tuple[float, float, float, float], cx: float, cy: float, r: float) -> float:
    """Distance from axis-aligned box (x0,y0,x1,y1) to circle center (cx,cy), minus r."""
    x0, y0, x1, y1 = box
    qx = max(x0, min(cx, x1))
    qy = max(y0, min(cy, y1))
    return math.hypot(cx - qx, cy - qy) - r


def _boxes_overlap(a: Tuple[float, float, float, float], b: Tuple[float, float, float, float], pad: float) -> bool:
    return not (
        a[2] + pad <= b[0]
        or b[2] + pad <= a[0]
        or a[3] + pad <= b[1]
        or b[3] + pad <= a[1]
    )


def _place_labels(
    dots: List[dict],
    plate_bounds: dict,
    feats: dict,
    cfg: dict,
) -> None:
    """
    Assign non-overlapping label positions and bounding boxes (x0, y0, x1, y1)
    to every dot dict in-place. Raises RuntimeError if any label cannot be placed cleanly.
    """
    pl = cfg["plate"]
    dcfg = pl["dots"]
    th = float(dcfg["text_height_mm"])
    cw = float(dcfg["text_char_width_ratio"])
    pad = float(dcfg["text_padding_mm"])
    r_off0 = float(dcfg["text_offset_mm"])
    ring_r = marker_radius_mm(cfg)
    edge_clr = 2.0

    # Collect obstacle circles (all dot rings, scale dots, dowels, fiducials)
    obs_circles: List[Tuple[float, float, float]] = [
        (d["x"], d["y"], ring_r) for d in dots
    ]
    for sx, sy in feats["scale_pts"]:
        obs_circles.append((sx, sy, ring_r))
    dow_r = 0.5 * float(pl["dowel_pins"]["diameter_mm"]) + 1.0
    for dx_p, dy_p in feats["dowels"]:
        obs_circles.append((dx_p, dy_p, dow_r))
    fid_r = 0.5 * float(pl["fiducials"]["size_mm"]) + 1.0
    for _, (fx, fy) in feats["fiducials"]:
        obs_circles.append((fx, fy, fid_r))

    # Obstacle boxes (scale text, legend)
    obs_boxes: List[Tuple[float, float, float, float]] = []
    sc = pl["scale_check"]
    sc_th = float(sc["text_height_mm"])
    sc_w = len(sc["label"]) * sc_th * cw
    sc_xc = float(sc["x_center_mm"])
    sc_ty = feats["scale_y"] + ring_r + 1.5
    obs_boxes.append((sc_xc - 0.5 * sc_w, sc_ty, sc_xc + 0.5 * sc_w, sc_ty + sc_th))

    wf = pl["world_frame_arrow"]
    lx, ly = [float(v) for v in wf["legend_xy_mm"]]
    L = float(wf["length_mm"])
    obs_boxes.append((lx - 4.0, ly - 4.0, lx + L + 12.0, ly + L + 10.0))

    base_cutout_poly = feats["base_cutout_poly"]
    placed_boxes: List[Tuple[float, float, float, float]] = []

    angles_deg = [
        0.0, 90.0, 180.0, 270.0, 45.0, 135.0, 225.0, 315.0,
        22.5, 67.5, 112.5, 157.5, 202.5, 247.5, 292.5, 337.5,
    ]
    radii_try = [r_off0, r_off0 + 1.2, r_off0 + 2.4, r_off0 + 3.6]

    for d in dots:
        label = d["id"]
        bw = len(label) * th * cw
        bh = th
        found = False
        for r_try in radii_try:
            if found:
                break
            for ang in angles_deg:
                ca = math.cos(math.radians(ang))
                sa = math.sin(math.radians(ang))
                # Box center positioned so nearest edge is ~r_try away from dot center
                bcx = d["x"] + (r_try + 0.5 * bw) * ca
                bcy = d["y"] + (r_try + 0.5 * bh) * sa
                box = (bcx - 0.5 * bw, bcy - 0.5 * bh, bcx + 0.5 * bw, bcy + 0.5 * bh)

                # Inside plate outline
                if (
                    box[0] < plate_bounds["xmin"] + edge_clr
                    or box[2] > plate_bounds["xmax"] - edge_clr
                    or box[1] < plate_bounds["ymin"] + edge_clr
                    or box[3] > plate_bounds["ymax"] - edge_clr
                ):
                    continue

                # Outside base cutout (check all 4 corners + center)
                corners = np.array([
                    [box[0], box[1]], [box[2], box[1]], [box[2], box[3]], [box[0], box[3]],
                    [bcx, bcy],
                ])
                if np.min(signed_distance_to_polygon(corners, base_cutout_poly)) < 1.5:
                    continue

                # Clear of all obstacle circles
                if any(_rect_circle_clearance(box, ox, oy, orad) < pad for ox, oy, orad in obs_circles):
                    continue

                # Clear of fixed obstacle boxes and previously placed labels
                if any(_boxes_overlap(box, ob, pad) for ob in obs_boxes):
                    continue
                if any(_boxes_overlap(box, pb, pad) for pb in placed_boxes):
                    continue

                d["label_cx"] = bcx
                d["label_cy"] = bcy
                d["label_box"] = box
                placed_boxes.append(box)
                found = True
                break

        if not found:
            raise RuntimeError(f"Could not place non-overlapping label for {label} at ({d['x']:.2f}, {d['y']:.2f}).")


def _layer_attribs(lname: str, layers_cfg: dict, explicit_colors: bool) -> dict:
    """Build DXF dxfattribs dict with optional explicit ACI color for RDWorks."""
    attrs = {"layer": lname}
    if explicit_colors:
        attrs["color"] = int(layers_cfg[lname]["aci"])
    return attrs


def _add_dxf_text_polylines(
    msp,
    text: str,
    pos: Tuple[float, float],
    height: float,
    align: TextEntityAlignment,
    dxfattribs: dict,
) -> None:
    """Render text to closed vector LWPOLYLINE glyph contours for RDWorks compatibility."""
    if not text:
        return
    tp = TextPath((0.0, 0.0), text, size=height, prop=FontProperties(family="DejaVu Sans"))
    bb = tp.get_extents()
    if align == TextEntityAlignment.MIDDLE_CENTER:
        dx = pos[0] - 0.5 * (bb.xmin + bb.xmax)
        dy = pos[1] - 0.5 * (bb.ymin + bb.ymax)
    elif align == TextEntityAlignment.BOTTOM_CENTER:
        dx = pos[0] - 0.5 * (bb.xmin + bb.xmax)
        dy = pos[1] - bb.ymin
    elif align == TextEntityAlignment.MIDDLE_LEFT:
        dx = pos[0] - bb.xmin
        dy = pos[1] - 0.5 * (bb.ymin + bb.ymax)
    elif align == TextEntityAlignment.TOP_LEFT:
        dx = pos[0] - bb.xmin
        dy = pos[1] - bb.ymax
    else:
        dx = pos[0] - bb.xmin
        dy = pos[1] - bb.ymin

    for poly in tp.to_polygons(closed_only=True):
        pts: List[Tuple[float, float]] = []
        for vx, vy in poly:
            px, py = float(vx + dx), float(vy + dy)
            if not pts or math.hypot(px - pts[-1][0], py - pts[-1][1]) > 1e-6:
                pts.append((px, py))
        if len(pts) > 1 and math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) <= 1e-6:
            pts.pop()
        if len(pts) >= 3:
            msp.add_lwpolyline(pts, close=True, dxfattribs=dxfattribs)


def _write_dxf(
    out_path: Path,
    dots: List[dict],
    plate_bounds: dict,
    feats: dict,
    cfg: dict,
) -> None:
    kerf, _ = _get_kerf_mm(cfg)
    pl = cfg["plate"]
    laser_cfg = cfg["laser"]
    layers_cfg = laser_cfg["layers"]
    dxf_ver = str(laser_cfg.get("dxf_version", "R2000"))
    text_polys = bool(laser_cfg.get("text_as_polylines", True))
    inc_hatch = bool(laser_cfg.get("include_hatch", False))
    exp_colors = bool(laser_cfg.get("explicit_entity_colors", True))

    doc = ezdxf.new(dxf_ver)
    doc.units = ezdxf.units.MM
    doc.header["$INSUNITS"] = 4
    msp = doc.modelspace()

    for lname, lprops in layers_cfg.items():
        if lname not in doc.layers:
            doc.layers.add(lname, color=int(lprops["aci"]))

    def attr(lname: str) -> dict:
        return _layer_attribs(lname, layers_cfg, exp_colors)

    def emit_text(
        txt: str,
        pos: Tuple[float, float],
        h: float,
        al: TextEntityAlignment,
        lname: str = "ETCH_FILL",
    ) -> None:
        if text_polys:
            _add_dxf_text_polylines(msp, txt, pos, h, al, attr(lname))
        else:
            t = msp.add_text(txt, height=h, dxfattribs={**attr(lname), "style": "Standard"})
            t.set_placement(pos, align=al)

    # 1. CUT layer: Outer rounded rectangle (+kerf/2), base cutout (-kerf/2), dowel holes (-kerf/2)
    xmin, xmax = plate_bounds["xmin"] - 0.5 * kerf, plate_bounds["xmax"] + 0.5 * kerf
    ymin, ymax = plate_bounds["ymin"] - 0.5 * kerf, plate_bounds["ymax"] + 0.5 * kerf
    msp.dxf.extmin = (xmin, ymin, 0.0)
    msp.dxf.extmax = (xmax, ymax, 0.0)
    r_corner = float(pl["corner_radius_mm"]) + 0.5 * kerf
    outer_poly = rounded_rect_points(xmin, xmax, ymin, ymax, r_corner, n_arc=16)
    msp.add_lwpolyline([tuple(p) for p in outer_poly], close=True, dxfattribs=attr("CUT"))

    # Base cutout (internal hole -> smaller path by kerf/2 so final hole matches target)
    cutout_poly = base_contour_points(cfg, offset_mm=float(pl["base_cutout_clearance_mm"]) - 0.5 * kerf)
    msp.add_lwpolyline([tuple(p) for p in cutout_poly], close=True, dxfattribs=attr("CUT"))

    # Dowel pin through-holes
    dowel_r = 0.5 * float(pl["dowel_pins"]["diameter_mm"]) - 0.5 * kerf
    for dx_p, dy_p in feats["dowels"]:
        msp.add_circle((dx_p, dy_p), dowel_r, dxfattribs=attr("CUT"))

    # 2. ETCH_FILL layer: point ID labels (+ closed circles, optional HATCH when marker_style = dot) + scale label
    crosshair = _use_crosshair(cfg)
    dot_r = 0.5 * float(pl["dots"]["dot_diameter_mm"])
    th = float(pl["dots"]["text_height_mm"])
    for d in dots:
        if not crosshair:
            msp.add_circle((d["x"], d["y"]), dot_r, dxfattribs=attr("ETCH_FILL"))
            if inc_hatch:
                hatch = msp.add_hatch(color=int(layers_cfg["ETCH_FILL"]["aci"]), dxfattribs=attr("ETCH_FILL"))
                ep = hatch.paths.add_edge_path()
                ep.add_arc(center=(d["x"], d["y"]), radius=dot_r, start_angle=0, end_angle=360)

        emit_text(d["id"], (d["label_cx"], d["label_cy"]), th, TextEntityAlignment.MIDDLE_CENTER)

    # Scale check markers & text
    sc = pl["scale_check"]
    if not crosshair:
        for sx, sy in feats["scale_pts"]:
            msp.add_circle((sx, sy), dot_r, dxfattribs=attr("ETCH_FILL"))
            if inc_hatch:
                hatch = msp.add_hatch(color=int(layers_cfg["ETCH_FILL"]["aci"]), dxfattribs=attr("ETCH_FILL"))
                ep = hatch.paths.add_edge_path()
                ep.add_arc(center=(sx, sy), radius=dot_r, start_angle=0, end_angle=360)

    ring_r = marker_radius_mm(cfg)
    emit_text(
        sc["label"],
        (float(sc["x_center_mm"]), feats["scale_y"] + ring_r + 3.0),
        float(sc["text_height_mm"]),
        TextEntityAlignment.BOTTOM_CENTER,
    )

    # 3. ETCH_LINE layer: point crosshairs (or rings), scale markers & line, fiducials, base footprint, arrows, vial rack
    def _add_marker(cx: float, cy: float) -> None:
        if crosshair:
            msp.add_line((cx - ring_r, cy), (cx + ring_r, cy), dxfattribs=attr("ETCH_LINE"))
            msp.add_line((cx, cy - ring_r), (cx, cy + ring_r), dxfattribs=attr("ETCH_LINE"))
        else:
            msp.add_circle((cx, cy), ring_r, dxfattribs=attr("ETCH_LINE"))

    for d in dots:
        _add_marker(d["x"], d["y"])

    for sx, sy in feats["scale_pts"]:
        _add_marker(sx, sy)
    msp.add_line(
        (feats["scale_pts"][0][0] + ring_r, feats["scale_y"]),
        (feats["scale_pts"][1][0] - ring_r, feats["scale_y"]),
        dxfattribs=attr("ETCH_LINE"),
    )

    # 3 corner crosshair fiducials
    fid_half = 0.5 * float(pl["fiducials"]["size_mm"])
    for _, (fx, fy) in feats["fiducials"]:
        msp.add_line((fx - fid_half, fy), (fx + fid_half, fy), dxfattribs=attr("ETCH_LINE"))
        msp.add_line((fx, fy - fid_half), (fx, fy + fid_half), dxfattribs=attr("ETCH_LINE"))
        if not crosshair:
            msp.add_circle((fx, fy), fid_half, dxfattribs=attr("ETCH_LINE"))

    # Visual base footprint (exact Base_Base nominal outline)
    base_nom = base_contour_points(cfg, offset_mm=0.0)
    msp.add_lwpolyline([tuple(p) for p in base_nom], close=True, dxfattribs=attr("ETCH_LINE"))

    # World-frame X/Y arrows at legend_xy_mm + J1 marker pointing to (42.5, 0)
    wf = pl["world_frame_arrow"]
    lx, ly = [float(v) for v in wf["legend_xy_mm"]]
    L = float(wf["length_mm"])
    hl = float(wf["head_length_mm"])
    hw = 0.5 * float(wf["head_width_mm"])
    wth = float(wf["text_height_mm"])

    # +X arrow
    msp.add_line((lx, ly), (lx + L, ly), dxfattribs=attr("ETCH_LINE"))
    msp.add_lwpolyline([(lx + L - hl, ly + hw), (lx + L, ly), (lx + L - hl, ly - hw)], dxfattribs=attr("ETCH_LINE"))
    emit_text("X+", (lx + L + 2.5, ly), wth, TextEntityAlignment.MIDDLE_LEFT)

    # +Y arrow
    msp.add_line((lx, ly), (lx, ly + L), dxfattribs=attr("ETCH_LINE"))
    msp.add_lwpolyline([(lx - hw, ly + L - hl), (lx, ly + L), (lx + hw, ly + L - hl)], dxfattribs=attr("ETCH_LINE"))
    emit_text("Y+", (lx, ly + L + 2.5), wth, TextEntityAlignment.BOTTOM_CENTER)

    j1x, j1y = [float(v) for v in wf["origin_mm"]]
    # J1 callout near right edge of cutout (pointing toward J1 inside cutout)
    j1_note_x = float(cfg["robot"]["base_footprint"]["x_max_mm"]) + float(pl["base_cutout_clearance_mm"]) + 4.0
    msp.add_line((j1x, j1y), (j1_note_x, j1y), dxfattribs=attr("ETCH_LINE"))
    emit_text(f"J1 ({j1x:.1f},{j1y:.1f})", (j1_note_x + 1.5, j1y), wth, TextEntityAlignment.MIDDLE_LEFT)

    # Origin callout near BL fiducial
    emit_text(
        f"WORLD FRAME [mm]  PLATE BL=({plate_bounds['xmin']:.2f},{plate_bounds['ymin']:.2f})",
        (lx, ly - 8.0),
        wth,
        TextEntityAlignment.TOP_LEFT,
    )

    # Optional 3x3 vial rack outline
    vr = pl["vial_rack"]
    if vr.get("enabled", True):
        vr_r = 0.5 * float(vr["vial_diameter_mm"])
        for vx, vy in feats["vials"]:
            msp.add_circle((vx, vy), vr_r, dxfattribs=attr("ETCH_LINE"))
        rcx, rcy = [float(v) for v in vr["center_xy_mm"]]
        half_span = float(vr["pitch_mm"]) + vr_r + float(vr["outline_margin_mm"])
        rack_rect = rounded_rect_points(rcx - half_span, rcx + half_span, rcy - half_span, rcy + half_span, 3.0)
        msp.add_lwpolyline([tuple(p) for p in rack_rect], close=True, dxfattribs=attr("ETCH_LINE"))

    doc.saveas(str(out_path))


def _write_svg(
    out_path: Path,
    dots: List[dict],
    plate_bounds: dict,
    feats: dict,
    cfg: dict,
) -> None:
    """
    Write clean standalone SVG in mm units. Uses an outer Y-flip group so DXF/world +Y is up
    while keeping viewBox dimensions in exact mm.
    """
    kerf, _ = _get_kerf_mm(cfg)
    pl = cfg["plate"]
    layers_cfg = cfg["laser"]["layers"]

    xmin, xmax = plate_bounds["xmin"] - 0.5 * kerf, plate_bounds["xmax"] + 0.5 * kerf
    ymin, ymax = plate_bounds["ymin"] - 0.5 * kerf, plate_bounds["ymax"] + 0.5 * kerf
    W = xmax - xmin
    H = ymax - ymin

    def sx(x: float) -> float:
        return x - xmin

    def sy(y: float) -> float:
        return ymax - y

    def poly_str(pts: np.ndarray) -> str:
        return " ".join(f"{sx(p[0]):.4f},{sy(p[1]):.4f}" for p in pts)

    cut_col = layers_cfg["CUT"]["rgb"]
    cut_sw = float(layers_cfg["CUT"]["stroke_mm"])
    ef_col = layers_cfg["ETCH_FILL"]["rgb"]
    el_col = layers_cfg["ETCH_LINE"]["rgb"]
    el_sw = float(layers_cfg["ETCH_LINE"]["stroke_mm"])

    r_corner = float(pl["corner_radius_mm"]) + 0.5 * kerf
    outer_poly = rounded_rect_points(xmin, xmax, ymin, ymax, r_corner, n_arc=16)
    cutout_poly = base_contour_points(cfg, offset_mm=float(pl["base_cutout_clearance_mm"]) - 0.5 * kerf)
    dowel_r = 0.5 * float(pl["dowel_pins"]["diameter_mm"]) - 0.5 * kerf
    dot_r = 0.5 * float(pl["dots"]["dot_diameter_mm"])
    ring_r = marker_radius_mm(cfg)
    crosshair = _use_crosshair(cfg)
    th = float(pl["dots"]["text_height_mm"])

    def svg_marker(cx: float, cy: float) -> List[str]:
        if crosshair:
            return [
                f'    <line x1="{sx(cx - ring_r):.4f}" y1="{sy(cy):.4f}" x2="{sx(cx + ring_r):.4f}" y2="{sy(cy):.4f}" />',
                f'    <line x1="{sx(cx):.4f}" y1="{sy(cy - ring_r):.4f}" x2="{sx(cx):.4f}" y2="{sy(cy + ring_r):.4f}" />',
            ]
        return [f'    <circle cx="{sx(cx):.4f}" cy="{sy(cy):.4f}" r="{ring_r:.4f}" />']

    parts: List[str] = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.4f}mm" height="{H:.4f}mm" viewBox="0 0 {W:.4f} {H:.4f}">',
        f'  <!-- World coordinate mapping: x_world = x_svg + ({xmin:.4f}), y_world = ({ymax:.4f}) - y_svg -->',
        f'  <g id="CUT" fill="none" stroke="{cut_col}" stroke-width="{cut_sw}">',
        f'    <polygon points="{poly_str(outer_poly)}" />',
        f'    <polygon points="{poly_str(cutout_poly)}" />',
    ]
    for dx_p, dy_p in feats["dowels"]:
        parts.append(f'    <circle cx="{sx(dx_p):.4f}" cy="{sy(dy_p):.4f}" r="{dowel_r:.4f}" />')
    parts.append("  </g>")

    parts.append(f'  <g id="ETCH_LINE" fill="none" stroke="{el_col}" stroke-width="{el_sw}">')
    for d in dots:
        parts.extend(svg_marker(d["x"], d["y"]))
    for s_x, s_y in feats["scale_pts"]:
        parts.extend(svg_marker(s_x, s_y))
    parts.append(
        f'    <line x1="{sx(feats["scale_pts"][0][0] + ring_r):.4f}" y1="{sy(feats["scale_y"]):.4f}" '
        f'x2="{sx(feats["scale_pts"][1][0] - ring_r):.4f}" y2="{sy(feats["scale_y"]):.4f}" />'
    )
    fid_half = 0.5 * float(pl["fiducials"]["size_mm"])
    for _, (fx, fy) in feats["fiducials"]:
        parts.append(f'    <line x1="{sx(fx-fid_half):.4f}" y1="{sy(fy):.4f}" x2="{sx(fx+fid_half):.4f}" y2="{sy(fy):.4f}" />')
        parts.append(f'    <line x1="{sx(fx):.4f}" y1="{sy(fy-fid_half):.4f}" x2="{sx(fx):.4f}" y2="{sy(fy+fid_half):.4f}" />')
        if not crosshair:
            parts.append(f'    <circle cx="{sx(fx):.4f}" cy="{sy(fy):.4f}" r="{fid_half:.4f}" />')

    # Legend arrows
    wf = pl["world_frame_arrow"]
    lx, ly = [float(v) for v in wf["legend_xy_mm"]]
    L = float(wf["length_mm"])
    parts.append(f'    <line x1="{sx(lx):.4f}" y1="{sy(ly):.4f}" x2="{sx(lx+L):.4f}" y2="{sy(ly):.4f}" />')
    parts.append(f'    <line x1="{sx(lx):.4f}" y1="{sy(ly):.4f}" x2="{sx(lx):.4f}" y2="{sy(ly+L):.4f}" />')

    vr = pl["vial_rack"]
    if vr.get("enabled", True):
        vr_r = 0.5 * float(vr["vial_diameter_mm"])
        for vx, vy in feats["vials"]:
            parts.append(f'    <circle cx="{sx(vx):.4f}" cy="{sy(vy):.4f}" r="{vr_r:.4f}" />')
        rcx, rcy = [float(v) for v in vr["center_xy_mm"]]
        hs = float(vr["pitch_mm"]) + vr_r + float(vr["outline_margin_mm"])
        rack_rect = rounded_rect_points(rcx - hs, rcx + hs, rcy - hs, rcy + hs, 3.0)
        parts.append(f'    <polygon points="{poly_str(rack_rect)}" />')
    parts.append("  </g>")

    parts.append(f'  <g id="ETCH_FILL" fill="{ef_col}" stroke="none" font-family="monospace">')
    for d in dots:
        if not crosshair:
            parts.append(f'    <circle cx="{sx(d["x"]):.4f}" cy="{sy(d["y"]):.4f}" r="{dot_r:.4f}" />')
        parts.append(
            f'    <text x="{sx(d["label_cx"]):.4f}" y="{sy(d["label_cy"]):.4f}" font-size="{th:.3f}" '
            f'text-anchor="middle" dominant-baseline="central">{d["id"]}</text>'
        )
    if not crosshair:
        for s_x, s_y in feats["scale_pts"]:
            parts.append(f'    <circle cx="{sx(s_x):.4f}" cy="{sy(s_y):.4f}" r="{dot_r:.4f}" />')
    sc = pl["scale_check"]
    parts.append(
        f'    <text x="{sx(float(sc["x_center_mm"])):.4f}" y="{sy(feats["scale_y"] + ring_r + 3.0):.4f}" '
        f'font-size="{float(sc["text_height_mm"]):.3f}" text-anchor="middle">{sc["label"]}</text>'
    )
    wth = float(wf["text_height_mm"])
    parts.append(f'    <text x="{sx(lx+L+2.5):.4f}" y="{sy(ly):.4f}" font-size="{wth:.3f}" dominant-baseline="central">X+</text>')
    parts.append(f'    <text x="{sx(lx):.4f}" y="{sy(ly+L+2.5):.4f}" font-size="{wth:.3f}" text-anchor="middle">Y+</text>')
    parts.append("  </g>")
    parts.append("</svg>\n")

    out_path.write_text("\n".join(parts), encoding="utf-8")


def _plot_reach_check(
    out_path: Path,
    reach: dict,
    dots: List[dict],
    feats: dict,
    cfg: dict,
) -> None:
    pb = reach["plate_bounds"]
    pl = cfg["plate"]
    rob = cfg["robot"]
    j1x, j1y = [float(v) for v in rob["j1_xy_mm"]]

    fig, ax = plt.subplots(figsize=(10.5, 9.0), dpi=200)
    vpts = reach["valid_pts"]
    ax.scatter(vpts[::2, 0], vpts[::2, 1], s=1.0, c="#bfe6f2", alpha=0.55, label="Reachable region (3 deg margin)")

    # Outer plate outline
    outer = rounded_rect_points(pb["xmin"], pb["xmax"], pb["ymin"], pb["ymax"], float(pl["corner_radius_mm"]))
    ax.add_patch(MplPolygon(outer, closed=True, fill=False, edgecolor="red", linewidth=1.5, label=f"Plate CUT ({pb['width']:.1f}x{pb['height']:.1f} mm)"))

    # Base footprint & 15 mm exclusion
    base_nom = reach["base_poly"]
    base_excl = base_contour_points(cfg, offset_mm=float(pl["base_clearance_mm"]))
    ax.add_patch(MplPolygon(base_nom, closed=True, facecolor="#ddd", edgecolor="black", linewidth=1.2, label="Base_Base footprint"))
    ax.add_patch(MplPolygon(base_excl, closed=True, fill=False, edgecolor="red", linestyle="--", linewidth=1.0, label=f"Base +{pl['base_clearance_mm']}mm excl."))

    # Column R60 + 15 mm exclusion
    col_r = float(rob["column_radius_mm"])
    col_excl = col_r + float(pl["column_clearance_mm"])
    ax.add_patch(Circle((j1x, j1y), col_r, fill=False, edgecolor="orange", linewidth=1.2, label=f"Column R={col_r:.0f}mm"))
    ax.add_patch(Circle((j1x, j1y), col_excl, fill=False, edgecolor="orange", linestyle="--", linewidth=1.0, label=f"Column +{pl['column_clearance_mm']}mm excl."))

    # Vial rack
    vr = pl["vial_rack"]
    if vr.get("enabled", True):
        for i, (vx, vy) in enumerate(feats["vials"]):
            ax.add_patch(Circle((vx, vy), 0.5 * float(vr["vial_diameter_mm"]), fill=False, edgecolor="purple", linewidth=1.0, label="3x3 Vial Rack" if i == 0 else None))

    # Dots
    tr = np.array([[d["x"], d["y"]] for d in dots if d["set"] == "train"])
    te = np.array([[d["x"], d["y"]] for d in dots if d["set"] == "test"])
    ax.scatter(tr[:, 0], tr[:, 1], s=14, c="#1f77b4", label=f"Train dots ({len(tr)})", zorder=4)
    ax.scatter(te[:, 0], te[:, 1], s=18, c="#d62728", marker="^", label=f"Test dots ({len(te)})", zorder=5)

    # Dowels & scale dots
    dow = np.array(feats["dowels"])
    ax.scatter(dow[:, 0], dow[:, 1], s=40, c="green", marker="x", label="4 mm Dowel holes", zorder=6)

    ax.set_aspect("equal")
    ax.set_xlim(pb["xmin"] - 25, pb["xmax"] + 25)
    ax.set_ylim(pb["ymin"] - 25, pb["ymax"] + 25)
    ax.grid(True, linestyle=":", alpha=0.4)
    ax.set_xlabel("World X [mm]")
    ax.set_ylabel("World Y [mm]")
    ax.set_title("SCARA4 Calibration Reachability & Plate Check")
    ax.legend(loc="upper right", fontsize=8, framealpha=0.92)
    fig.tight_layout()
    fig.savefig(str(out_path))
    plt.close(fig)


def _plot_plate_preview(
    out_path: Path,
    dots: List[dict],
    plate_bounds: dict,
    feats: dict,
    cfg: dict,
) -> None:
    pl = cfg["plate"]
    outer = rounded_rect_points(plate_bounds["xmin"], plate_bounds["xmax"], plate_bounds["ymin"], plate_bounds["ymax"], float(pl["corner_radius_mm"]))
    cutout = feats["base_cutout_poly"]
    base_nom = base_contour_points(cfg, offset_mm=0.0)
    dot_r = 0.5 * float(pl["dots"]["dot_diameter_mm"])
    ring_r = marker_radius_mm(cfg)
    crosshair = _use_crosshair(cfg)

    def plot_marker(cx: float, cy: float, color: str, lw: float) -> None:
        if crosshair:
            ax.plot([cx - ring_r, cx + ring_r], [cy, cy], color=color, linewidth=lw)
            ax.plot([cx, cx], [cy - ring_r, cy + ring_r], color=color, linewidth=lw)
        else:
            ax.add_patch(Circle((cx, cy), dot_r, facecolor=color, edgecolor="none"))
            ax.add_patch(Circle((cx, cy), ring_r, fill=False, edgecolor="blue", linewidth=lw))

    fig, ax = plt.subplots(figsize=(12, 10), dpi=240)
    ax.add_patch(MplPolygon(outer, closed=True, facecolor="#f7fbff", edgecolor="red", linewidth=1.4, label="CUT (Plate & Cutout & Dowels)"))
    ax.add_patch(MplPolygon(cutout, closed=True, facecolor="#efefef", edgecolor="red", linewidth=1.2))
    rack_suffix = " / Rack" if pl["vial_rack"].get("enabled", True) else ""
    ax.add_patch(MplPolygon(base_nom, closed=True, fill=False, edgecolor="blue", linestyle="--", linewidth=0.8, label=f"ETCH_LINE (Nominal Base / Rings{rack_suffix})"))

    for dx_p, dy_p in feats["dowels"]:
        ax.add_patch(Circle((dx_p, dy_p), 0.5 * float(pl["dowel_pins"]["diameter_mm"]), facecolor="white", edgecolor="red", linewidth=1.2))

    for d in dots:
        c_fill = "black" if d["set"] == "train" else "#8b0000"
        plot_marker(d["x"], d["y"], c_fill, 0.4)
        ax.text(d["label_cx"], d["label_cy"], d["id"], fontsize=4.2, ha="center", va="center", color=c_fill)

    for sx, sy in feats["scale_pts"]:
        plot_marker(sx, sy, "black", 0.5)
    ax.plot([feats["scale_pts"][0][0] + ring_r, feats["scale_pts"][1][0] - ring_r], [feats["scale_y"], feats["scale_y"]], color="blue", linewidth=0.8)
    ax.text(float(pl["scale_check"]["x_center_mm"]), feats["scale_y"] + ring_r + 3.0, pl["scale_check"]["label"], fontsize=6, ha="center", va="bottom")

    for _, (fx, fy) in feats["fiducials"]:
        fh = 0.5 * float(pl["fiducials"]["size_mm"])
        ax.plot([fx - fh, fx + fh], [fy, fy], color="blue", linewidth=0.8)
        ax.plot([fx, fx], [fy - fh, fy + fh], color="blue", linewidth=0.8)
        if not crosshair:
            ax.add_patch(Circle((fx, fy), fh, fill=False, edgecolor="blue", linewidth=0.6))

    vr = pl["vial_rack"]
    if vr.get("enabled", True):
        vr_r = 0.5 * float(vr["vial_diameter_mm"])
        for vx, vy in feats["vials"]:
            ax.add_patch(Circle((vx, vy), vr_r, fill=False, edgecolor="blue", linewidth=0.6))
        rcx, rcy = [float(v) for v in vr["center_xy_mm"]]
        hs = float(vr["pitch_mm"]) + vr_r + float(vr["outline_margin_mm"])
        ax.add_patch(Rectangle((rcx - hs, rcy - hs), 2 * hs, 2 * hs, fill=False, edgecolor="blue", linewidth=0.6))

    wf = pl["world_frame_arrow"]
    lx, ly = [float(v) for v in wf["legend_xy_mm"]]
    L = float(wf["length_mm"])
    ax.annotate("", xy=(lx + L, ly), xytext=(lx, ly), arrowprops=dict(arrowstyle="->", color="blue", lw=1.2))
    ax.annotate("", xy=(lx, ly + L), xytext=(lx, ly), arrowprops=dict(arrowstyle="->", color="blue", lw=1.2))
    ax.text(lx + L + 3, ly, "X+", fontsize=6, va="center")
    ax.text(lx, ly + L + 3, "Y+", fontsize=6, ha="center")

    ax.set_aspect("equal")
    ax.set_xlim(plate_bounds["xmin"] - 15, plate_bounds["xmax"] + 15)
    ax.set_ylim(plate_bounds["ymin"] - 15, plate_bounds["ymax"] + 15)
    ax.set_xlabel("World X [mm]")
    ax.set_ylabel("World Y [mm]")
    ax.set_title(f"Calibration Plate Layout Preview ({plate_bounds['width']:.1f} x {plate_bounds['height']:.1f} mm, 5 mm Cast Acrylic)")
    ax.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(str(out_path))
    plt.close(fig)


def generate_plate(cfg: dict, out_dir: Path) -> dict:
    """Run full calibration plate pipeline and return metadata for verification checks."""
    reach = sample_reachable_region(cfg)
    pb = reach["plate_bounds"]
    feats = compute_plate_features(pb, cfg)

    # Filter candidate interior and boundary points for edge/cutout/feature clearance
    v_mask = filter_valid_dots(reach["valid_pts"], pb, feats, cfg)
    b_mask = filter_valid_dots(reach["boundary_pts"], pb, feats, cfg)
    cand_pts = reach["valid_pts"][v_mask]
    cand_bnd = reach["boundary_pts"][b_mask]

    train_pts, test_pts = _select_200_points(cand_pts, cand_bnd, cfg)

    dots: List[dict] = []
    for label_prefix, arr, sname in [("T", train_pts, "train"), ("V", test_pts, "test")]:
        q1s, q2s, ok = ik_planar_vec(arr[:, 0], arr[:, 1], cfg)
        if not np.all(ok):
            raise RuntimeError("Selected point failed IK.")
        for idx, (pt, q1, q2) in enumerate(zip(arr, q1s, q2s), start=1):
            dots.append({
                "id": f"{label_prefix}{idx:03d}",
                "set": sname,
                "x": float(pt[0]),
                "y": float(pt[1]),
                "q1_deg": float(q1),
                "z_mm": 0.0,
                "q2_deg": float(q2),
                "q3_deg": 0.0,
            })

    _place_labels(dots, pb, feats, cfg)

    # Save points.csv
    csv_path = out_dir / "points.csv"
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["id", "set", "x_world_mm", "y_world_mm", "q1_deg", "z_mm", "q2_deg", "q3_deg"])
        for d in dots:
            w.writerow([
                d["id"], d["set"],
                f"{d['x']:.6f}", f"{d['y']:.6f}",
                f"{d['q1_deg']:.6f}", f"{d['z_mm']:.6f}",
                f"{d['q2_deg']:.6f}", f"{d['q3_deg']:.6f}",
            ])

    _write_dxf(out_dir / "plate.dxf", dots, pb, feats, cfg)
    _write_svg(out_dir / "plate.svg", dots, pb, feats, cfg)
    _plot_reach_check(out_dir / "reach_check.png", reach, dots, feats, cfg)
    _plot_plate_preview(out_dir / "plate_preview.png", dots, pb, feats, cfg)

    vial_res = check_vial_rack(cfg)
    kerf, kerf_is_todo = _get_kerf_mm(cfg)

    return {
        "plate_bounds": pb,
        "dots": dots,
        "features": feats,
        "reach": reach,
        "vial_check": vial_res,
        "kerf_mm": kerf,
        "kerf_is_todo": kerf_is_todo,
    }
