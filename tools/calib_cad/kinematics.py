"""
Planar kinematics, exact CAD base footprint geometry, and workspace reachability
for SCARA4. All dimensions are read dynamically from config.yaml.
"""

from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple
import numpy as np


def wrap_deg(angle_deg: np.ndarray | float) -> np.ndarray | float:
    """Wrap angle(s) in degrees to (-180, 180]."""
    return (np.asarray(angle_deg) + 180.0) % 360.0 - 180.0


def fk_planar(q1_rel_deg: np.ndarray | float, q2_rel_deg: np.ndarray | float, cfg: dict) -> Tuple[np.ndarray, np.ndarray]:
    """Forward kinematics from relative joint angles (deg) to World XY (mm)."""
    rob = cfg["robot"]
    j1x, j1y = rob["j1_xy_mm"]
    L1 = float(rob["L1_mm"])
    L2 = float(rob["L2_mm"])
    t1 = np.deg2rad(float(rob["q1_home_deg"]) + np.asarray(q1_rel_deg, dtype=float))
    t2 = np.deg2rad(float(rob["q2_home_deg"]) + np.asarray(q2_rel_deg, dtype=float))
    x = j1x + L1 * np.cos(t1) + L2 * np.cos(t1 + t2)
    y = j1y + L1 * np.sin(t1) + L2 * np.sin(t1 + t2)
    return x, y


def ik_planar(x: float, y: float, cfg: dict) -> Optional[Tuple[float, float]]:
    """
    Analytical inverse kinematics from World XY (mm) to relative joint angles
    (q1_rel_deg, q2_rel_deg), keeping the elbow on the same side as home.
    Returns None if outside geometric reach [|L1-L2|, L1+L2].
    """
    rob = cfg["robot"]
    j1x, j1y = rob["j1_xy_mm"]
    L1 = float(rob["L1_mm"])
    L2 = float(rob["L2_mm"])
    elbow_sign = float(rob["elbow_sign"])

    dx = float(x) - float(j1x)
    dy = float(y) - float(j1y)
    r2 = dx * dx + dy * dy
    c2 = (r2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
    if c2 < -1.0 or c2 > 1.0:
        return None
    c2 = max(-1.0, min(1.0, c2))
    t2 = elbow_sign * math.acos(c2)
    t1 = math.atan2(dy, dx) - math.atan2(L2 * math.sin(t2), L1 + L2 * math.cos(t2))

    q1_rel = float(wrap_deg(math.degrees(t1) - float(rob["q1_home_deg"])))
    q2_rel = float(wrap_deg(math.degrees(t2) - float(rob["q2_home_deg"])))
    return q1_rel, q2_rel


def ik_planar_vec(xs: np.ndarray, ys: np.ndarray, cfg: dict) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Vectorized IK for arrays of World XY coordinates."""
    rob = cfg["robot"]
    j1x, j1y = rob["j1_xy_mm"]
    L1 = float(rob["L1_mm"])
    L2 = float(rob["L2_mm"])
    elbow_sign = float(rob["elbow_sign"])

    dx = np.asarray(xs, dtype=float) - float(j1x)
    dy = np.asarray(ys, dtype=float) - float(j1y)
    r2 = dx * dx + dy * dy
    c2 = (r2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
    valid = (c2 >= -1.0) & (c2 <= 1.0)
    c2_safe = np.clip(c2, -1.0, 1.0)
    t2 = elbow_sign * np.arccos(c2_safe)
    t1 = np.arctan2(dy, dx) - np.arctan2(L2 * np.sin(t2), L1 + L2 * np.cos(t2))

    q1_rel = wrap_deg(np.rad2deg(t1) - float(rob["q1_home_deg"]))
    q2_rel = wrap_deg(np.rad2deg(t2) - float(rob["q2_home_deg"]))
    return q1_rel, q2_rel, valid


def base_contour_points(cfg: dict, offset_mm: float = 0.0, n_arc: int = 24) -> np.ndarray:
    """
    Generate closed 2D polygon (N, 2) of the Base_Base outline, optionally expanded
    outward by `offset_mm`. Matches the exact CAD geometry:
      left edge x_min, right side filleted with R=60 centered at (47.5, +-10.0),
      left corners filleted with R=3.0 (or 3.0 + offset).
    """
    bf = cfg["robot"]["base_footprint"]
    xmin = float(bf["x_min_mm"]) - offset_mm
    xmax = float(bf["x_max_mm"]) + offset_mm
    ymin = float(bf["y_min_mm"]) - offset_mm
    ymax = float(bf["y_max_mm"]) + offset_mm
    r_right = float(bf["right_fillet_r_mm"]) + offset_mm
    r_left = max(0.0, float(bf["left_fillet_r_mm"]) + offset_mm)

    c_br, c_tr = bf["right_fillet_centers_xy_mm"]
    # Verify consistency: c_br = (47.5, -10.0), r_right = 60 -> right x=107.5, bottom y=-70.0
    pts: List[Tuple[float, float]] = []

    # Bottom-left corner arc: center (xmin + r_left, ymin + r_left), angle 180 -> 270
    if r_left > 1e-6:
        cx, cy = xmin + r_left, ymin + r_left
        for a in np.linspace(math.pi, 1.5 * math.pi, max(6, n_arc // 3), endpoint=True):
            pts.append((cx + r_left * math.cos(a), cy + r_left * math.sin(a)))
    else:
        pts.append((xmin, ymin))

    # Bottom-right fillet: center c_br, angle 270 -> 360
    for a in np.linspace(1.5 * math.pi, 2.0 * math.pi, n_arc, endpoint=True):
        pts.append((float(c_br[0]) + r_right * math.cos(a), float(c_br[1]) + r_right * math.sin(a)))

    # Top-right fillet: center c_tr, angle 0 -> 90
    for a in np.linspace(0.0, 0.5 * math.pi, n_arc, endpoint=True):
        pts.append((float(c_tr[0]) + r_right * math.cos(a), float(c_tr[1]) + r_right * math.sin(a)))

    # Top-left corner arc: center (xmin + r_left, ymax - r_left), angle 90 -> 180
    if r_left > 1e-6:
        cx, cy = xmin + r_left, ymax - r_left
        for a in np.linspace(0.5 * math.pi, math.pi, max(6, n_arc // 3), endpoint=True):
            pts.append((cx + r_left * math.cos(a), cy + r_left * math.sin(a)))
    else:
        pts.append((xmin, ymax))

    return np.asarray(pts, dtype=float)


def signed_distance_to_polygon(pts_xy: np.ndarray, poly: np.ndarray) -> np.ndarray:
    """
    Exact Euclidean signed distance from points (M, 2) to a closed polygon (N, 2).
    Positive outside, negative inside.
    """
    pts = np.atleast_2d(pts_xy)
    p1 = poly
    p2 = np.roll(poly, -1, axis=0)
    edge = p2 - p1                          # (N, 2)
    edge_len2 = np.sum(edge * edge, axis=1) # (N,)
    edge_len2 = np.where(edge_len2 < 1e-12, 1e-12, edge_len2)

    # Vectorized segment distance: shape (M, N, 2)
    diff = pts[:, None, :] - p1[None, :, :]
    t = np.clip(np.sum(diff * edge[None, :, :], axis=2) / edge_len2[None, :], 0.0, 1.0)
    proj = p1[None, :, :] + t[:, :, None] * edge[None, :, :]
    dist = np.min(np.linalg.norm(pts[:, None, :] - proj, axis=2), axis=1)

    # Winding / ray-casting inside test
    px = pts[:, 0:1]
    py = pts[:, 1:2]
    x1, y1 = p1[:, 0][None, :], p1[:, 1][None, :]
    x2, y2 = p2[:, 0][None, :], p2[:, 1][None, :]
    cond = (y1 > py) != (y2 > py)
    x_int = (x2 - x1) * (py - y1) / np.where((y2 - y1) == 0, 1e-12, (y2 - y1)) + x1
    inside = (np.sum(cond & (px < x_int), axis=1) % 2) == 1
    return np.where(inside, -dist, dist)


def rounded_rect_points(xmin: float, xmax: float, ymin: float, ymax: float, r: float, n_arc: int = 16) -> np.ndarray:
    """Closed CCW polygon for an axis-aligned rounded rectangle."""
    r = max(0.0, min(r, 0.5 * (xmax - xmin), 0.5 * (ymax - ymin)))
    if r < 1e-6:
        return np.array([[xmin, ymin], [xmax, ymin], [xmax, ymax], [xmin, ymax]], dtype=float)
    pts: List[Tuple[float, float]] = []
    corners = [
        (xmin + r, ymin + r, math.pi, 1.5 * math.pi),
        (xmax - r, ymin + r, 1.5 * math.pi, 2.0 * math.pi),
        (xmax - r, ymax - r, 0.0, 0.5 * math.pi),
        (xmin + r, ymax - r, 0.5 * math.pi, math.pi),
    ]
    for cx, cy, a0, a1 in corners:
        for a in np.linspace(a0, a1, n_arc, endpoint=True):
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return np.asarray(pts, dtype=float)


def sample_reachable_region(cfg: dict) -> Dict[str, object]:
    """
    Sample joint space finely inside limits with `joint_margin_deg`, map with FK,
    filter out points closer than `base_clearance_mm` to Base_Base and closer than
    `column_radius_mm + column_clearance_mm` to J1, and compute the minimal enclosing
    plate rectangle (with `outer_margin_mm`).
    """
    rob = cfg["robot"]
    pl = cfg["plate"]
    margin_deg = float(pl["joint_margin_deg"])
    step_deg = float(pl["sample_step_deg"])
    j1_min, j1_max = [float(v) for v in rob["limits_rel_home"]["j1_deg"]]
    j2_min, j2_max = [float(v) for v in rob["limits_rel_home"]["j2_deg"]]

    q1_vals = np.arange(j1_min + margin_deg, j1_max - margin_deg + 1e-9, step_deg)
    q2_vals = np.arange(j2_min + margin_deg, j2_max - margin_deg + 1e-9, step_deg)
    Q1, Q2 = np.meshgrid(q1_vals, q2_vals, indexing="ij")
    X, Y = fk_planar(Q1.ravel(), Q2.ravel(), cfg)
    pts = np.column_stack([X, Y])

    base_poly = base_contour_points(cfg, offset_mm=0.0)
    dist_base = signed_distance_to_polygon(pts, base_poly)

    j1x, j1y = rob["j1_xy_mm"]
    dist_col = np.hypot(pts[:, 0] - float(j1x), pts[:, 1] - float(j1y))

    base_clr = float(pl["base_clearance_mm"])
    col_clr = float(rob["column_radius_mm"]) + float(pl["column_clearance_mm"])

    mask = (dist_base >= base_clr) & (dist_col >= col_clr)
    raw_pts = pts[mask]

    outer_margin = float(pl["outer_margin_mm"])
    plate_bounds = {
        "xmin": float(np.min(raw_pts[:, 0]) - outer_margin),
        "xmax": float(np.max(raw_pts[:, 0]) + outer_margin),
        "ymin": float(np.min(raw_pts[:, 1]) - outer_margin),
        "ymax": float(np.max(raw_pts[:, 1]) + outer_margin),
    }
    plate_bounds["width"] = plate_bounds["xmax"] - plate_bounds["xmin"]
    plate_bounds["height"] = plate_bounds["ymax"] - plate_bounds["ymin"]

    # Symmetrically trim plate_bounds if max_width_mm / max_height_mm are configured
    max_w = pl.get("max_width_mm")
    if max_w is not None and plate_bounds["width"] > float(max_w):
        excess = plate_bounds["width"] - float(max_w)
        plate_bounds["xmin"] += 0.5 * excess
        plate_bounds["xmax"] -= 0.5 * excess
        plate_bounds["width"] = float(max_w)

    max_h = pl.get("max_height_mm")
    if max_h is not None and plate_bounds["height"] > float(max_h):
        excess = plate_bounds["height"] - float(max_h)
        plate_bounds["ymin"] += 0.5 * excess
        plate_bounds["ymax"] -= 0.5 * excess
        plate_bounds["height"] = float(max_h)

    # Clip candidate mask to edge_clearance_mm inside the (possibly trimmed) plate bounds
    edge_clr = float(pl["edge_clearance_mm"])
    mask &= (
        (pts[:, 0] >= plate_bounds["xmin"] + edge_clr - 1e-6)
        & (pts[:, 0] <= plate_bounds["xmax"] - edge_clr + 1e-6)
        & (pts[:, 1] >= plate_bounds["ymin"] + edge_clr - 1e-6)
        & (pts[:, 1] <= plate_bounds["ymax"] - edge_clr + 1e-6)
    )
    valid_pts = pts[mask]
    valid_q1 = Q1.ravel()[mask]
    valid_q2 = Q2.ravel()[mask]

    # Outer workspace boundary & J1 end boundary points (among clipped valid points)
    grid_mask = mask.reshape(Q1.shape)
    boundary_indices: List[Tuple[int, int]] = []
    n1, n2 = Q1.shape
    for i in range(n1):
        for j in range(n2):
            if not grid_mask[i, j]:
                continue
            is_bnd = (
                i == 0 or i == n1 - 1 or j == 0 or j == n2 - 1
                or not grid_mask[i - 1, j] or not grid_mask[i + 1, j]
                or not grid_mask[i, j - 1] or not grid_mask[i, j + 1]
            )
            if is_bnd:
                boundary_indices.append((i, j))
    bnd_pts = np.array([[X.reshape(Q1.shape)[i, j], Y.reshape(Q1.shape)[i, j]] for i, j in boundary_indices])
    bnd_q1 = np.array([Q1[i, j] for i, j in boundary_indices])
    bnd_q2 = np.array([Q2[i, j] for i, j in boundary_indices])

    return {
        "valid_pts": valid_pts,
        "valid_q1": valid_q1,
        "valid_q2": valid_q2,
        "boundary_pts": bnd_pts,
        "boundary_q1": bnd_q1,
        "boundary_q2": bnd_q2,
        "base_poly": base_poly,
        "plate_bounds": plate_bounds,
    }


def compute_plate_features(plate_bounds: dict, cfg: dict) -> dict:
    """Compute exact world positions of fiducials, scale check dots, dowel pins, cutout, and vial rack."""
    pl = cfg["plate"]
    xmin, xmax, ymin, ymax = plate_bounds["xmin"], plate_bounds["xmax"], plate_bounds["ymin"], plate_bounds["ymax"]

    # Fiducials
    inset = float(pl["fiducials"]["inset_from_edge_mm"])
    corner_coords = {
        "BL": (xmin + inset, ymin + inset),
        "BR": (xmax - inset, ymin + inset),
        "TL": (xmin + inset, ymax - inset),
        "TR": (xmax - inset, ymax - inset),
    }
    fiducials = [(c, corner_coords[c]) for c in pl["fiducials"]["corners"]]

    # Scale check dots (250.000 mm apart along X)
    sc = pl["scale_check"]
    sc_dist = float(sc["distance_mm"])
    sc_xc = float(sc["x_center_mm"])
    sc_y = ymin + float(sc["y_offset_from_bottom_mm"])
    scale_pts = [(sc_xc - 0.5 * sc_dist, sc_y), (sc_xc + 0.5 * sc_dist, sc_y)]

    # Dowel pins
    dowels = [(float(p[0]), float(p[1])) for p in pl["dowel_pins"]["positions_world_mm"]]

    # Base cutout contour (Base_Base + cutout clearance)
    cutout_clr = float(pl["base_cutout_clearance_mm"])
    base_cutout_poly = base_contour_points(cfg, offset_mm=cutout_clr)

    # 3x3 Vial rack centers
    vr = pl["vial_rack"]
    vials: List[Tuple[float, float]] = []
    if vr.get("enabled", True):
        rcx, rcy = [float(v) for v in vr["center_xy_mm"]]
        pitch = float(vr["pitch_mm"])
        rows, cols = int(vr["rows"]), int(vr["cols"])
        for ir in range(rows):
            for ic in range(cols):
                vx = rcx + (ic - 0.5 * (cols - 1)) * pitch
                vy = rcy + (ir - 0.5 * (rows - 1)) * pitch
                vials.append((vx, vy))

    return {
        "fiducials": fiducials,
        "scale_pts": scale_pts,
        "scale_y": sc_y,
        "dowels": dowels,
        "base_cutout_poly": base_cutout_poly,
        "vials": vials,
    }


def filter_valid_dots(pts_xy: np.ndarray, plate_bounds: dict, feats: dict, cfg: dict) -> np.ndarray:
    """
    Boolean mask of candidate points (N, 2) that satisfy ALL reachability, joint-margin,
    base/column clearance, edge/cutout clearance, and non-overlap constraints with
    fiducials, scale-check zone, and dowel holes.
    """
    pts = np.atleast_2d(pts_xy)
    rob = cfg["robot"]
    pl = cfg["plate"]
    margin_deg = float(pl["joint_margin_deg"])
    j1_min, j1_max = [float(v) for v in rob["limits_rel_home"]["j1_deg"]]
    j2_min, j2_max = [float(v) for v in rob["limits_rel_home"]["j2_deg"]]

    q1, q2, ik_ok = ik_planar_vec(pts[:, 0], pts[:, 1], cfg)
    ok = (
        ik_ok
        & (q1 >= j1_min + margin_deg - 1e-6)
        & (q1 <= j1_max - margin_deg + 1e-6)
        & (q2 >= j2_min + margin_deg - 1e-6)
        & (q2 <= j2_max - margin_deg + 1e-6)
    )

    # Base & Column clearance
    base_poly = base_contour_points(cfg, offset_mm=0.0)
    dist_base = signed_distance_to_polygon(pts, base_poly)
    ok &= dist_base >= float(pl["base_clearance_mm"]) - 1e-6

    # Cutout edge clearance (>= 8 mm from cutout poly as well)
    dist_cutout = signed_distance_to_polygon(pts, feats["base_cutout_poly"])
    edge_clr = float(pl["edge_clearance_mm"])
    ok &= dist_cutout >= edge_clr - 1e-6

    j1x, j1y = rob["j1_xy_mm"]
    dist_col = np.hypot(pts[:, 0] - float(j1x), pts[:, 1] - float(j1y))
    ok &= dist_col >= (float(rob["column_radius_mm"]) + float(pl["column_clearance_mm"]) - 1e-6)

    # Outer plate edge clearance (>= 8 mm)
    ok &= (
        (pts[:, 0] >= plate_bounds["xmin"] + edge_clr - 1e-6)
        & (pts[:, 0] <= plate_bounds["xmax"] - edge_clr + 1e-6)
        & (pts[:, 1] >= plate_bounds["ymin"] + edge_clr - 1e-6)
        & (pts[:, 1] <= plate_bounds["ymax"] - edge_clr + 1e-6)
    )

    # Fiducials clearance
    fid_clr = float(pl["fiducials"]["clearance_mm"])
    for _, (fx, fy) in feats["fiducials"]:
        ok &= np.hypot(pts[:, 0] - fx, pts[:, 1] - fy) >= fid_clr

    # Dowel holes clearance
    dow_clr = float(pl["dowel_pins"]["clearance_mm"]) + 0.5 * float(pl["dowel_pins"]["diameter_mm"])
    for dx_p, dy_p in feats["dowels"]:
        ok &= np.hypot(pts[:, 0] - dx_p, pts[:, 1] - dy_p) >= dow_clr

    # Scale bar rectangle exclusion (so dots never collide with scale dots/text)
    sc = pl["scale_check"]
    sc_x0, sc_x1 = feats["scale_pts"][0][0] - float(sc["exclusion_pad_x_mm"]), feats["scale_pts"][1][0] + float(sc["exclusion_pad_x_mm"])
    sc_y0, sc_y1 = feats["scale_y"] - float(sc["exclusion_pad_y_mm"]), feats["scale_y"] + float(sc["exclusion_pad_y_mm"]) + float(sc["text_height_mm"])
    in_scale = (pts[:, 0] >= sc_x0) & (pts[:, 0] <= sc_x1) & (pts[:, 1] >= sc_y0) & (pts[:, 1] <= sc_y1)
    ok &= ~in_scale

    # World frame legend exclusion
    wf = pl["world_frame_arrow"]
    lx, ly = [float(v) for v in wf["legend_xy_mm"]]
    L = float(wf["length_mm"])
    pad = float(wf["exclusion_pad_mm"])
    in_legend = (pts[:, 0] >= lx - pad) & (pts[:, 0] <= lx + L + pad) & (pts[:, 1] >= ly - pad) & (pts[:, 1] <= ly + L + pad)
    ok &= ~in_legend

    return ok


def check_vial_rack(cfg: dict) -> List[dict]:
    """Verify reachability (with joint_margin_deg) of all 3x3 vial rack positions."""
    vr = cfg["plate"]["vial_rack"]
    rob = cfg["robot"]
    margin_deg = float(cfg["plate"]["joint_margin_deg"])
    j1_min, j1_max = [float(v) for v in rob["limits_rel_home"]["j1_deg"]]
    j2_min, j2_max = [float(v) for v in rob["limits_rel_home"]["j2_deg"]]

    rcx, rcy = [float(v) for v in vr["center_xy_mm"]]
    pitch = float(vr["pitch_mm"])
    rows, cols = int(vr["rows"]), int(vr["cols"])
    results = []
    idx = 1
    for ir in range(rows):
        for ic in range(cols):
            vx = rcx + (ic - 0.5 * (cols - 1)) * pitch
            vy = rcy + (ir - 0.5 * (rows - 1)) * pitch
            sol = ik_planar(vx, vy, cfg)
            if sol is None:
                results.append({"vial": idx, "x": vx, "y": vy, "ok": False, "q1_deg": None, "q2_deg": None})
            else:
                q1, q2 = sol
                ok = (j1_min + margin_deg <= q1 <= j1_max - margin_deg) and (j2_min + margin_deg <= q2 <= j2_max - margin_deg)
                results.append({"vial": idx, "x": vx, "y": vy, "ok": ok, "q1_deg": q1, "q2_deg": q2})
            idx += 1
    return results
