"""Parametric CAD generator (V2) for RM65-6FB Stepper Apple-Picking Parallel Gripper.

V2 Structural Upgrade ("Guide & Drive Separation" — industrial parallel-gripper standard):
  - Two hardened Ø6 mm x 136 mm chrome steel guide rods at X = ±19 mm, Z = 80 mm
  - Four LM6UU (6x12x19 mm) linear ball bearings pressed into two symmetric full-width
    centered saddle carriages (05_rack_saddle_x2.stl)
  - Apple fingers mount centered at X = 0 directly on the rigid dual-rod saddle bridge:
      * Eliminates X-offset cantilever torsion (M_z = 0)
      * Transfers 100% of the 60 mm overturning bending moment (M_x) into the steel rods
      * Toothed racks carry pure linear Y thrust only
  - Rigid enclosed rail-clamp end towers on top cover (03_gearbox_rail_cover.stl)

Outputs:
  - 6 watertight, manifold, 3D-printable STL files (mm) in OUT_DIR/STL/
  - Editable parametric OpenSCAD source in OUT_DIR/rm65_apple_gripper.scad
  - Multi-angle ray-traced CAD preview sheets
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import shutil
import numpy as np
import open3d as o3d
from PIL import Image, ImageDraw, ImageFont


OUT_DIR = Path(r"E:\机械臂\夹爪")
STL_DIR = OUT_DIR / "STL"
ART_DIR = OUT_DIR
SCRATCH_DIR = Path(r"C:\Temp\rm65_gripper_tmp")
RM65_ASSETS = Path(r"E:\机械臂\单果实遮挡判定\assets\rm65")

# ---------------------------------------------------------------------------
# Core Parametric Dimensions (all in mm)
# ---------------------------------------------------------------------------
FLANGE_PCD = 49.0         # RM65-6FB official 6x M4 bolt circle
FLANGE_M4_D = 4.4
FLANGE_CBORE_D = 8.0
FLANGE_CENTER_D = 16.0
FLANGE_THICK = 8.0

MOUNT_X = 23.0
MOUNT_Y = 28.0
MOUNT_M4_D = 4.4

NEMA_BOLT = 31.0          # NEMA 17 standard 31x31 mm M3
NEMA_M3_D = 3.4
NEMA_PILOT_D = 22.6
MOTOR_BAY_Z0 = 8.0
MOTOR_WALL_Z0 = 50.0      # 42 mm bay fits 42-23 & 42-28 + Emm42_V5.0
MOTOR_WALL_Z1 = 56.0

MOD = 1.5
Z_TEETH = 16
ALPHA_DEG = 20.0
PITCH_R = MOD * Z_TEETH / 2.0        # 12.0 mm
GEAR_Z0 = 56.4
GEAR_Z1 = 67.6
CAVITY_Z0 = 56.0
CAVITY_Z1 = 68.0
LID_Z0 = 68.0
LID_Z1 = 73.0             # 5 mm top cover deck (685ZZ seated cleanly inside)

# V2 Dual Linear Guide Rods (2x Ø6 mm x 136 mm chrome steel + 4x LM6UU 6x12x19 mm)
GEARBOX_X = 56.0          # X in [-28, +28] (still slimmer than RMG24's 60 mm!)
GEARBOX_Y = 144.0         # Y in [-72, +72] -> solid 6 mm rail end towers at ±[66, 72]
RAIL_END_Y = 66.0         # inner clear span Y in [-66, +66] (132 mm clear rail span)
ROD_X = 19.0              # two parallel Ø6 mm rods at X = ±19.0 mm (38 mm wide span!)
ROD_Z = 82.0              # rod centerline height
ROD_D = 6.0
LM6UU_OD = 12.15          # 12.0 mm OD + 0.15 mm FDM slip/press fit
SADDLE_LEN_Y = 21.0       # encloses 19 mm LM6UU with 1 mm end retention shoulders
SADDLE_Z0 = 74.0          # 1.0 mm clear above lid Z=73
SADDLE_Z1 = 90.0          # flat top mounting deck for centered apple fingers

RACK_X_BACK = 24.5
RACK_PITCH_X = PITCH_R    # 12.0 mm
RACK_Z0 = 56.3
RACK_Z1 = 67.7

# Stroke & Apple Grasp Envelope (V2)
#   Closed: Y_mount = 25 mm -> saddle Y in [14.5, 35.5], inner pad Y = 22 mm -> 44 mm opening
#   Mid:    Y_mount = 41 mm -> saddle Y in [30.5, 51.5], inner pad Y = 38 mm -> 76 mm opening (Ø80 apple)
#   Open:   Y_mount = 55 mm -> saddle Y in [44.5, 65.5], inner pad Y = 52 mm -> 104 mm opening (100% inside ±66!)
Y_MOUNT_MID = 41.0
Y_DELTA_OPEN = +14.0
Y_DELTA_CLOSED = -16.0
TCP_Z = 128.0


# ---------------------------------------------------------------------------
# Fast, Exact Watertight 2D Polygon-with-Holes Triangulation & Solid Extrusion
# ---------------------------------------------------------------------------
def _area2(poly: np.ndarray) -> float:
    x, y = poly[:, 0], poly[:, 1]
    return float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def _ensure_ccw(poly: np.ndarray) -> np.ndarray:
    p = np.asarray(poly, dtype=float)
    return p if _area2(p) > 0 else p[::-1].copy()


def _ensure_cw(poly: np.ndarray) -> np.ndarray:
    p = np.asarray(poly, dtype=float)
    return p if _area2(p) < 0 else p[::-1].copy()


def _points_in_tri_batch(pts: np.ndarray, a: np.ndarray, b: np.ndarray, c: np.ndarray, eps=1e-9) -> np.ndarray:
    v0 = c - a
    v1 = b - a
    v2 = pts - a
    dot00 = float(np.dot(v0, v0))
    dot01 = float(np.dot(v0, v1))
    dot11 = float(np.dot(v1, v1))
    denom = dot00 * dot11 - dot01 * dot01
    if abs(denom) < 1e-18:
        return np.zeros(len(pts), dtype=bool)
    dot02 = v2 @ v0
    dot12 = v2 @ v1
    u = (dot11 * dot02 - dot01 * dot12) / denom
    v = (dot00 * dot12 - dot01 * dot02) / denom
    return (u >= -eps) & (v >= -eps) & (u + v <= 1.0 + eps)


def _in_cone(prev_p: np.ndarray, curr_p: np.ndarray, next_p: np.ndarray, target: np.ndarray) -> bool:
    def cross(u, v):
        return float(u[0] * v[1] - u[1] * v[0])
    d_prev = prev_p - curr_p
    d_next = next_p - curr_p
    d_tgt = target - curr_p
    if cross(d_next, d_prev) >= 0:
        return cross(d_next, d_tgt) >= -1e-9 and cross(d_tgt, d_prev) >= -1e-9
    return not (cross(d_prev, d_tgt) > 1e-9 and cross(d_tgt, d_next) > 1e-9)


def _merge_hole(outer_pts: np.ndarray, outer_ids: list[int],
                hole_pts: np.ndarray, hole_ids: list[int]) -> tuple[np.ndarray, list[int]]:
    hi = int(np.argmax(hole_pts[:, 0]))
    M = hole_pts[hi]
    n = len(outer_pts)

    best_x = float("inf")
    best_edge = -1
    for i in range(n):
        a, b = outer_pts[i], outer_pts[(i + 1) % n]
        if (a[1] > M[1]) == (b[1] > M[1]):
            continue
        t = (M[1] - a[1]) / (b[1] - a[1])
        ix = a[0] + t * (b[0] - a[0])
        if ix >= M[0] - 1e-9 and ix < best_x:
            best_x = ix
            best_edge = i

    if best_edge < 0:
        oi = int(np.argmin(np.linalg.norm(outer_pts - M, axis=1)))
    else:
        a, b = outer_pts[best_edge], outer_pts[(best_edge + 1) % n]
        if abs(a[0] - b[0]) < 1e-7:
            P_idx = best_edge if abs(a[1] - M[1]) <= abs(b[1] - M[1]) else (best_edge + 1) % n
        else:
            P_idx = best_edge if a[0] >= b[0] else (best_edge + 1) % n
        P = outer_pts[P_idx]
        best_pt = np.array([best_x, M[1]])
        inside = _points_in_tri_batch(outer_pts, M, best_pt, P, eps=1e-9)
        oi = P_idx
        best_angle = float("inf")
        best_dist = float("inf")
        for i in np.flatnonzero(inside):
            v = outer_pts[i]
            if np.allclose(v, M) or np.allclose(v, P):
                continue
            if not _in_cone(outer_pts[(i - 1) % n], v, outer_pts[(i + 1) % n], M):
                continue
            ang = abs(math.atan2(v[1] - M[1], v[0] - M[0]))
            dist = float(np.hypot(v[0] - M[0], v[1] - M[1]))
            if ang < best_angle - 1e-9 or (abs(ang - best_angle) <= 1e-9 and dist < best_dist):
                best_angle = ang
                best_dist = dist
                oi = int(i)
        same_occ = [k for k in range(n) if np.allclose(outer_pts[k], outer_pts[oi], atol=1e-9)]
        if len(same_occ) > 1:
            for k in same_occ:
                if _in_cone(outer_pts[(k - 1) % n], outer_pts[k], outer_pts[(k + 1) % n], M):
                    oi = k
                    break

    rot_pts = np.vstack((hole_pts[hi:], hole_pts[:hi], hole_pts[hi : hi + 1]))
    rot_ids = hole_ids[hi:] + hole_ids[:hi] + [hole_ids[hi]]
    new_pts = np.vstack((outer_pts[: oi + 1], rot_pts, outer_pts[oi:]))
    new_ids = outer_ids[: oi + 1] + rot_ids + outer_ids[oi:]
    return new_pts, new_ids


def _ear_clip_fast(pts: np.ndarray, ids: list[int]) -> list[tuple[int, int, int]]:
    idx = list(range(len(pts)))
    tris: list[tuple[int, int, int]] = []
    guard = len(idx) * len(idx) + 20
    while len(idx) > 3 and guard > 0:
        guard -= 1
        m = len(idx)
        active_pts = pts[idx]
        ear_k = -1
        for k in range(m):
            i0, i1, i2 = idx[(k - 1) % m], idx[k], idx[(k + 1) % m]
            a, b, c = pts[i0], pts[i1], pts[i2]
            cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
            if cross <= 1e-11:
                continue
            xmin, xmax = min(a[0], b[0], c[0]) - 1e-8, max(a[0], b[0], c[0]) + 1e-8
            ymin, ymax = min(a[1], b[1], c[1]) - 1e-8, max(a[1], b[1], c[1]) + 1e-8
            cand = ((active_pts[:, 0] >= xmin) & (active_pts[:, 0] <= xmax) &
                    (active_pts[:, 1] >= ymin) & (active_pts[:, 1] <= ymax))
            cand[(k - 1) % m] = False
            cand[k] = False
            cand[(k + 1) % m] = False
            blocked = False
            if np.any(cand):
                c_pts = active_pts[np.flatnonzero(cand)]
                same = (
                    (np.abs(c_pts[:, 0] - a[0]) + np.abs(c_pts[:, 1] - a[1]) < 1e-8) |
                    (np.abs(c_pts[:, 0] - b[0]) + np.abs(c_pts[:, 1] - b[1]) < 1e-8) |
                    (np.abs(c_pts[:, 0] - c[0]) + np.abs(c_pts[:, 1] - c[1]) < 1e-8)
                )
                c_pts = c_pts[~same]
                if len(c_pts) and np.any(_points_in_tri_batch(c_pts, a, b, c, eps=1e-10)):
                    blocked = True
            if not blocked:
                ear_k = k
                break
        if ear_k >= 0:
            i0, i1, i2 = idx[(ear_k - 1) % m], idx[ear_k], idx[(ear_k + 1) % m]
            c0, c1, c2 = ids[i0], ids[i1], ids[i2]
            if len({c0, c1, c2}) == 3:
                tris.append((c0, c1, c2))
            idx.pop(ear_k)
        else:
            removed = False
            for k in range(m):
                i0, i1, i2 = idx[(k - 1) % m], idx[k], idx[(k + 1) % m]
                a, b, c = pts[i0], pts[i1], pts[i2]
                if abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) <= 1e-9:
                    idx.pop(k)
                    removed = True
                    break
            if not removed:
                break
    if len(idx) == 3:
        c0, c1, c2 = ids[idx[0]], ids[idx[1]], ids[idx[2]]
        if len({c0, c1, c2}) == 3:
            tris.append((c0, c1, c2))
    return tris


def extrude_polygon(
    outer: np.ndarray,
    z0: float,
    z1: float,
    holes: list[np.ndarray] | None = None,
    axis: str = "z",
) -> o3d.geometry.TriangleMesh:
    """Strictly watertight, manifold 3D extrusion along 'z' (XY), 'x' (YZ), or 'y' (ZX)."""
    outer_ccw = _ensure_ccw(outer)
    holes_cw = [_ensure_cw(h) for h in (holes or [])]

    loops = [outer_ccw] + holes_cw
    canon_xy: list[np.ndarray] = []
    loop_ids: list[list[int]] = []
    for lp in loops:
        ids = []
        for p in lp:
            ids.append(len(canon_xy))
            canon_xy.append(p)
        loop_ids.append(ids)

    merged_pts = outer_ccw.copy()
    merged_ids = list(loop_ids[0])
    order = sorted(range(len(holes_cw)), key=lambda i: float(np.max(holes_cw[i][:, 0])), reverse=True)
    for hi in order:
        merged_pts, merged_ids = _merge_hole(merged_pts, merged_ids, holes_cw[hi], loop_ids[hi + 1])

    cap_tris = _ear_clip_fast(merged_pts, merged_ids)
    canon_arr = np.asarray(canon_xy, dtype=float)
    n = len(canon_arr)

    verts = np.zeros((2 * n, 3), dtype=float)
    if axis == "z":
        verts[:n, :2] = canon_arr
        verts[:n, 2] = z0
        verts[n:, :2] = canon_arr
        verts[n:, 2] = z1
    elif axis == "x":
        verts[:n, 0] = z0
        verts[:n, 1:] = canon_arr
        verts[n:, 0] = z1
        verts[n:, 1:] = canon_arr
    elif axis == "y":
        # 2D (u, v) = (Z, X) -> right-handed Z x X = Y
        verts[:n, 2] = canon_arr[:, 0]
        verts[:n, 0] = canon_arr[:, 1]
        verts[:n, 1] = z0
        verts[n:, 2] = canon_arr[:, 0]
        verts[n:, 0] = canon_arr[:, 1]
        verts[n:, 1] = z1
    else:
        raise ValueError(axis)

    tris: list[tuple[int, int, int]] = []
    for a, b, c in cap_tris:
        tris.append((n + a, n + b, n + c))
        tris.append((a, c, b))
    for ids in loop_ids:
        m = len(ids)
        for k in range(m):
            i0 = ids[k]
            i1 = ids[(k + 1) % m]
            tris.append((i0, i1, n + i1))
            tris.append((i0, n + i1, n + i0))

    mesh = o3d.geometry.TriangleMesh(
        o3d.utility.Vector3dVector(verts),
        o3d.utility.Vector3iVector(np.asarray(tris, dtype=np.int32)),
    )
    mesh.compute_vertex_normals()
    assert mesh.is_watertight() and mesh.is_edge_manifold(), (
        f"Non-watertight extrusion: wt={mesh.is_watertight()} em={mesh.is_edge_manifold()} "
        f"axis={axis} n_holes={len(holes_cw)} n_cap={len(cap_tris)}"
    )
    return mesh


def combine_meshes(meshes: list[o3d.geometry.TriangleMesh]) -> tuple[o3d.geometry.TriangleMesh, float]:
    out = o3d.geometry.TriangleMesh()
    vol = 0.0
    for m in meshes:
        vol += m.get_volume()
        out += m
    out.compute_vertex_normals()
    return out, vol / 1000.0


# ---------------------------------------------------------------------------
# 2D Profile Primitives
# ---------------------------------------------------------------------------
def circle_poly(cx: float, cy: float, r: float, segs: int = 20) -> np.ndarray:
    t = np.linspace(0.0, 2.0 * math.pi, segs, endpoint=False)
    return np.column_stack((cx + r * np.cos(t), cy + r * np.sin(t)))


def rounded_rect_poly(x0: float, y0: float, x1: float, y1: float, r: float, segs: int = 5) -> np.ndarray:
    r = min(r, (x1 - x0) * 0.49, (y1 - y0) * 0.49)
    if r <= 1e-6:
        return np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], dtype=float)
    corners = [
        (x1 - r, y0 + r, -math.pi / 2, 0.0),
        (x1 - r, y1 - r, 0.0, math.pi / 2),
        (x0 + r, y1 - r, math.pi / 2, math.pi),
        (x0 + r, y0 + r, math.pi, 1.5 * math.pi),
    ]
    pts = []
    for cx, cy, a0, a1 in corners:
        for a in np.linspace(a0, a1, segs, endpoint=True):
            pts.append([cx + r * math.cos(a), cy + r * math.sin(a)])
    clean = [pts[0]]
    for p in pts[1:]:
        if math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > 1e-5:
            clean.append(p)
    if math.hypot(clean[0][0] - clean[-1][0], clean[0][1] - clean[-1][1]) <= 1e-5:
        clean.pop()
    return np.asarray(clean, dtype=float)


def d_shaft_hole_poly(cx: float, cy: float, d: float = 5.2, flat_from_center: float = 2.05, segs: int = 24) -> np.ndarray:
    r = d / 2.0
    ang_cut = math.acos(min(0.999, flat_from_center / r))
    angles = np.linspace(ang_cut, 2.0 * math.pi - ang_cut, segs)
    return np.asarray([[cx + r * math.cos(a), cy + r * math.sin(a)] for a in angles], dtype=float)


def involute_gear_poly(m: float = MOD, z: int = Z_TEETH, alpha_deg: float = ALPHA_DEG, backlash: float = 0.14) -> np.ndarray:
    alpha = math.radians(alpha_deg)
    rp = m * z / 2.0
    rb = rp * math.cos(alpha)
    ra = rp + m - 0.12
    rf = max(rb - 1.25 * m, rp - 1.25 * m)
    inv_alpha = math.tan(alpha) - alpha
    half_tooth = (math.pi / (2.0 * z)) - (backlash / (2.0 * rp))
    theta_b = half_tooth + inv_alpha

    pts = []
    for k in range(z):
        base_ang = k * (2.0 * math.pi / z)
        t_max = math.sqrt(max(0.0, (ra / rb) ** 2 - 1.0))
        t_vals = np.linspace(0.0, t_max, 5)
        root_ang = base_ang - theta_b - 0.03
        pts.append([rf * math.cos(root_ang), rf * math.sin(root_ang)])
        for t in t_vals:
            r = rb * math.sqrt(1.0 + t * t)
            ang = base_ang - theta_b + (t - math.atan(t))
            pts.append([r * math.cos(ang), r * math.sin(ang)])
        for t in t_vals[::-1]:
            r = rb * math.sqrt(1.0 + t * t)
            ang = base_ang + theta_b - (t - math.atan(t))
            pts.append([r * math.cos(ang), r * math.sin(ang)])
        root_ang2 = base_ang + theta_b + 0.03
        pts.append([rf * math.cos(root_ang2), rf * math.sin(root_ang2)])
    return np.asarray(pts, dtype=float)


# ---------------------------------------------------------------------------
# Build the 6 Printable Mechanical Parts (V2 Dual-Rod Centered Saddle)
# ---------------------------------------------------------------------------
def build_part_01_flange_base():
    """RM65-6FB Flange Adapter (Z = 0..8 mm): Ø49 mm PCD 6x M4 + 4x outer M4 mount wings."""
    outer = rounded_rect_poly(-29.5, -34.0, 29.5, 34.0, r=9.5, segs=6)
    rm65_small = [
        circle_poly(FLANGE_PCD / 2 * math.cos(math.radians(a)),
                    FLANGE_PCD / 2 * math.sin(math.radians(a)),
                    FLANGE_M4_D / 2, 16)
        for a in range(0, 360, 60)
    ]
    rm65_cbore = [
        circle_poly(FLANGE_PCD / 2 * math.cos(math.radians(a)),
                    FLANGE_PCD / 2 * math.sin(math.radians(a)),
                    FLANGE_CBORE_D / 2, 16)
        for a in range(0, 360, 60)
    ]
    center_hole = circle_poly(0.0, 0.0, FLANGE_CENTER_D / 2, 24)
    mount_holes = [circle_poly(sx * MOUNT_X, sy * MOUNT_Y, MOUNT_M4_D / 2, 16)
                   for sx in (-1, 1) for sy in (-1, 1)]
    mount_cbore = [circle_poly(sx * MOUNT_X, sy * MOUNT_Y, FLANGE_CBORE_D / 2, 16)
                   for sx in (-1, 1) for sy in (-1, 1)]
    bot = extrude_polygon(outer, 0.0, 3.82, [center_hole, *rm65_small, *mount_cbore], axis="z")
    top = extrude_polygon(outer, 3.80, FLANGE_THICK, [center_hole, *rm65_cbore, *mount_holes], axis="z")
    return combine_meshes([bot, top])


def build_part_02_motor_gearbox_body():
    """Coaxial NEMA 17 Motor Cage (Z = 8..56 mm) + Extended Twin-Track Gearbox (56 x 144 mm)."""
    meshes = []
    # 4 corner pillars Z = 8..50 mm
    for sx in (-1, 1):
        for sy in (-1, 1):
            px, py = sx * MOUNT_X, sy * MOUNT_Y
            pillar = rounded_rect_poly(px - 5.5, py - 5.5, px + 5.5, py + 5.5, r=2.5, segs=4)
            hole = circle_poly(px, py, 2.0, 14)
            meshes.append(extrude_polygon(pillar, MOTOR_BAY_Z0, MOTOR_WALL_Z0 + 0.05, [hole], axis="z"))

    # Gearbox floor & NEMA 17 deck (56 x 144 mm, Z = 50..56 mm)
    deck = rounded_rect_poly(-GEARBOX_X / 2, -GEARBOX_Y / 2, GEARBOX_X / 2, GEARBOX_Y / 2, r=5.0, segs=5)
    nema_pilot = circle_poly(0.0, 0.0, NEMA_PILOT_D / 2, 28)
    nema_holes = [circle_poly(sx * NEMA_BOLT / 2, sy * NEMA_BOLT / 2, NEMA_M3_D / 2, 14)
                  for sx in (-1, 1) for sy in (-1, 1)]
    meshes.append(extrude_polygon(deck, MOTOR_WALL_Z0, MOTOR_WALL_Z1 + 0.05, [nema_pilot, *nema_holes], axis="z"))

    # Side walls along Y (X in [24.8, 28] and [-28, -24.8], Z = 56..68 mm)
    for sx in (-1, 1):
        x0, x1 = (24.8, 28.0) if sx > 0 else (-28.0, -24.8)
        wall = rounded_rect_poly(x0, -GEARBOX_Y / 2, x1, GEARBOX_Y / 2, r=1.0, segs=3)
        meshes.append(extrude_polygon(wall, CAVITY_Z0, CAVITY_Z1, [], axis="z"))

    # Solid end walls at Y = ±[66, 72] mm closing the gearbox ends and carrying 4x M3 lid bolts
    for sy in (-1, 1):
        y0, y1 = (RAIL_END_Y, GEARBOX_Y / 2) if sy > 0 else (-GEARBOX_Y / 2, -RAIL_END_Y)
        end_blk = rounded_rect_poly(-25.0, y0, 25.0, y1, r=1.0, segs=3)
        end_holes = [circle_poly(sx * 10.0, sy * 69.0, 1.5, 14) for sx in (-1, 1)]
        meshes.append(extrude_polygon(end_blk, CAVITY_Z0, CAVITY_Z1, end_holes, axis="z"))

    # Two central guide ribs (X in [-9.5, +9.5], Y in ±[18, 66]) with 4x M3 lid bolts
    for sy in (-1, 1):
        y0, y1 = (18.0, RAIL_END_Y + 0.05) if sy > 0 else (-RAIL_END_Y - 0.05, -18.0)
        rib = rounded_rect_poly(-9.5, y0, 9.5, y1, r=2.0, segs=4)
        rib_holes = [circle_poly(0.0, sy * 32.0, 1.5, 14), circle_poly(0.0, sy * 54.0, 1.5, 14)]
        meshes.append(extrude_polygon(rib, CAVITY_Z0, CAVITY_Z1, rib_holes, axis="z"))

    return combine_meshes(meshes)


def build_part_03_gearbox_rail_cover():
    """V2 Top Gearbox Cover + Integrated Twin Ø6 mm Guide-Rod Clamping End Towers (Z = 68..90 mm).
    - Enclosed slots in deck (Z = 68..73 mm) for rack drive lugs directly under the bearing blocks
    - Center 685ZZ bearing pocket (Ø11.15 mm)
    - Rigid end towers at Y = ±[66, 72] mm holding BOTH Ø6 mm steel rods at X = ±19 mm, Z = 82 mm!
    """
    outer = rounded_rect_poly(-GEARBOX_X / 2, -GEARBOX_Y / 2, GEARBOX_X / 2, GEARBOX_Y / 2, r=5.0, segs=5)
    bearing_hole = circle_poly(0.0, 0.0, 11.15 / 2, 24)
    shaft_hole = circle_poly(0.0, 0.0, 6.0 / 2, 18)

    # Two enclosed drive-lug slots:
    #   Left rack lug (X in [14.5, 23.5]) travels Y in [18, 62]
    #   Right rack lug (X in [-23.5, -14.5]) travels Y in [-62, -18]
    slot_l = rounded_rect_poly(14.5, 16.0, 23.8, 63.0, r=2.0, segs=3)
    slot_r = rounded_rect_poly(-23.8, -63.0, -14.5, -16.0, r=2.0, segs=3)

    screw_pts = [(0.0, sy * y) for sy in (-1, 1) for y in (32.0, 54.0)]
    screw_holes = [circle_poly(x, y, 3.4 / 2, 14) for x, y in screw_pts]
    screw_cbore = [circle_poly(x, y, 6.2 / 2, 14) for x, y in screw_pts]

    end_bolts = [(sx * 10.0, sy * 69.0) for sx in (-1, 1) for sy in (-1, 1)]
    end_holes = [circle_poly(x, y, 3.4 / 2, 14) for x, y in end_bolts]

    # Deck layers (Z = 68..73 mm)
    lower = extrude_polygon(outer, LID_Z0, LID_Z0 + 2.02,
                            [bearing_hole, slot_l, slot_r, *screw_holes, *end_holes], axis="z")
    mid   = extrude_polygon(outer, LID_Z0 + 2.00, LID_Z1 - 0.98,
                            [bearing_hole, slot_l, slot_r, *screw_cbore, *end_holes], axis="z")
    top   = extrude_polygon(outer, LID_Z1 - 1.00, LID_Z1 + 0.05,
                            [shaft_hole, slot_l, slot_r, *screw_cbore, *end_holes], axis="z")

    # Two solid Rail End-Towers at Y in [+66, +72] and [-72, -66], rising Z = 73..90 mm
    # Built by extruding in Y (2D coords u=Z, v=X) with exact Ø6.15 mm rod sockets at (Z=82, X=±19)!
    tower_profile = rounded_rect_poly(LID_Z1 - 0.05, -27.5, SADDLE_Z1, 27.5, r=3.0, segs=4)
    rod_holes = [
        circle_poly(ROD_Z, -ROD_X, (ROD_D + 0.15) / 2, 20),
        circle_poly(ROD_Z, +ROD_X, (ROD_D + 0.15) / 2, 20),
    ]
    # Center weight-saving arch/bolt access pocket between X = -10..+10
    center_cut = rounded_rect_poly(LID_Z1 + 3.0, -9.5, SADDLE_Z1 - 3.0, 9.5, r=2.5, segs=3)
    tower_pos = extrude_polygon(tower_profile, RAIL_END_Y, GEARBOX_Y / 2, [*rod_holes, center_cut], axis="y")
    tower_neg = extrude_polygon(tower_profile, -GEARBOX_Y / 2, -RAIL_END_Y, [*rod_holes, center_cut], axis="y")

    return combine_meshes([lower, mid, top, tower_pos, tower_neg])


def build_part_04_pinion_gear():
    """Involute Pinion Gear (m=1.5, z=16, pitch Ø24 mm) with 5 mm D-shaft bore & 685ZZ top journal."""
    gear_outer = involute_gear_poly(MOD, Z_TEETH, ALPHA_DEG, backlash=0.14)
    d_bore = d_shaft_hole_poly(0.0, 0.0, d=5.2, flat_from_center=2.10, segs=24)
    gear_body = extrude_polygon(gear_outer, GEAR_Z0, GEAR_Z1, [d_bore], axis="z")
    bot_boss = extrude_polygon(circle_poly(0, 0, 6.5, 22), CAVITY_Z0 + 0.1, GEAR_Z0 + 0.05, [d_bore], axis="z")
    top_journal = extrude_polygon(circle_poly(0, 0, 4.92 / 2, 22), GEAR_Z1 - 0.05, LID_Z1 - 1.2, [], axis="z")
    return combine_meshes([gear_body, bot_boss, top_journal])


def build_part_05_rack_saddle(side: int = 1):
    """V2 Symmetric Dual-Rod Centered Saddle Carriage + Direct-Underneath Drive Rack (x2 identical!).
    - Full-width symmetric saddle (X in [-27, +27], Z in [74, 90], Y in [Y_mount ± 10.5])
    - Two precision Ø12.15 mm LM6UU linear bearing bores at X = ±19 mm, Z = 82 mm
    - Centered top finger mounting deck at X = 0 with 4x M3 (or 2x M4) mounting holes (zero torsion!)
    - Toothed rack sits directly underneath the +X bearing housing (pure linear Y thrust, zero cantilever!)
    """
    pitch = math.pi * MOD
    tan_a = math.tan(math.radians(ALPHA_DEG))
    addendum = MOD - 0.15
    dedendum = 1.25 * MOD
    x_tip = RACK_PITCH_X - addendum
    x_root = RACK_PITCH_X + dedendum
    backlash = 0.22
    w_pitch = pitch / 2.0 - backlash
    w_tip = w_pitch - 2.0 * addendum * tan_a
    w_root = w_pitch + 2.0 * dedendum * tan_a

    # 15 teeth aligned cleanly to pinion valleys: Y from -21.21 mm to +49.48 mm (in Mid Y_mount = 41 mm)
    # At Open (+14): tail at -7.2 mm (5 teeth engaged), front at +63.5 mm (inside +66 wall!)
    # At Closed (-16): tail at -37.2 mm (inside -66 wall!), front at +33.5 mm (under saddle [14.5, 35.5]!)
    y_start = -4.5 * pitch
    n_teeth = 15
    y_back_min = y_start - 1.5
    y_back_max = Y_MOUNT_MID + SADDLE_LEN_Y / 2.0 - 1.0  # +50.5 mm

    pts = [
        [RACK_X_BACK, y_back_min],
        [RACK_X_BACK, y_back_max],
        [x_root, y_back_max],
    ]
    for k in range(n_teeth - 1, -1, -1):
        yc = y_start + (k + 0.5) * pitch
        pts.append([x_root, yc + w_root / 2])
        pts.append([x_tip,  yc + w_tip / 2])
        pts.append([x_tip,  yc - w_tip / 2])
        pts.append([x_root, yc - w_root / 2])
    pts.append([x_root, y_back_min])

    # 1. Rack bar inside gearbox cavity (Z = 56.3..67.7 mm)
    rack_bar = extrude_polygon(np.asarray(pts, dtype=float), RACK_Z0, RACK_Z1 + 0.05, [], axis="z")

    # 2. Direct vertical drive lug straight up from rack into the +X bearing housing!
    #    ZERO cantilever: lug is at X in [15.2, 23.0], centered right under the +X LM6UU bearing (X = +19 mm)!
    lug_poly = rounded_rect_poly(15.2, Y_MOUNT_MID - 6.5, 23.0, Y_MOUNT_MID + 6.5, r=1.5, segs=3)
    drive_lug = extrude_polygon(lug_poly, RACK_Z1, SADDLE_Z0 + 1.0, [], axis="z")

    # 3. Symmetric Full-Width Centered Saddle (Y in [Y_mount - 10.5, Y_mount + 10.5])
    #    Extruded along Y (u=Z, v=X) with TWO precision Ø12.15 mm LM6UU bearing bores at (Z=82, X=±19)!
    #    Top flat deck at Z = 90 mm spans X in [-27, +27] for maximum torsional rigidity!
    saddle_profile = rounded_rect_poly(SADDLE_Z0, -27.0, SADDLE_Z1, 27.0, r=3.0, segs=4)
    lm6uu_holes = [
        circle_poly(ROD_Z, -ROD_X, LM6UU_OD / 2, 24),
        circle_poly(ROD_Z, +ROD_X, LM6UU_OD / 2, 24),
    ]
    # Lightweight center recess underneath the finger bridge (Z=74..83, X in [-9.5, +9.5]) to clear 685ZZ & save weight
    # Wait: keep center solid Z = 76..90 mm (14 mm thick solid bridge!) for ultra-high stiffness + vertical M4 finger bolt holes!
    y_s0 = Y_MOUNT_MID - SADDLE_LEN_Y / 2.0
    y_s1 = Y_MOUNT_MID + SADDLE_LEN_Y / 2.0
    saddle_body = extrude_polygon(saddle_profile, y_s0, y_s1, lm6uu_holes, axis="y")

    # 4. Top centered finger-mount boss pad (Z = 89.8..93.0 mm, X in [-13, +13], Y in [Y_mount±9])
    #    with 2x M4 wide-spaced holes at X = ±7.5 mm (directly over center bridge, zero offset!)
    pad_poly = rounded_rect_poly(-13.0, Y_MOUNT_MID - 9.0, 13.0, Y_MOUNT_MID + 9.0, r=2.5, segs=4)
    pad_holes = [
        circle_poly(-7.5, Y_MOUNT_MID, 4.3 / 2, 16),
        circle_poly( 7.5, Y_MOUNT_MID, 4.3 / 2, 16),
    ]
    top_pad = extrude_polygon(pad_poly, SADDLE_Z1 - 0.1, SADDLE_Z1 + 3.0, pad_holes, axis="z")

    mesh, vol = combine_meshes([rack_bar, drive_lug, saddle_body, top_pad])
    if side < 0:
        mesh.rotate(np.diag([-1.0, -1.0, 1.0]), center=(0.0, 0.0, 0.0))
        mesh.compute_vertex_normals()
    return mesh, vol


def build_part_06_apple_finger(side: int = 1):
    """V2 Ergonomic Concave Apple Finger (x2 identical, prints flat on X face with zero supports).
    Bolts centered at X = 0 onto saddle pad (Z = 93 mm) with 2x M4 screws spaced 15 mm apart.
    """
    ym = Y_MOUNT_MID          # 41.0 mm
    y_inner_mid = ym - 3.0    # 38.0 mm -> 76 mm mid opening (44 mm closed, 104 mm open!)
    z_base = SADDLE_Z1 + 3.0  # 93.0 mm
    z_tcp = TCP_Z             # 128.0 mm
    r_cup = 44.0

    z_arc = np.linspace(104.0, 154.0, 16)
    y_arc_in = (y_inner_mid - r_cup) + np.sqrt(np.maximum(1.0, r_cup**2 - (z_arc - z_tcp)**2))

    # Wide sturdy base flange sitting directly on saddle top pad (Z = 93..98 mm)
    base_plate = rounded_rect_poly(-13.5, ym - 9.0, 13.5, ym + 9.0, r=2.5, segs=4)
    bolt_holes = [
        circle_poly(-7.5, ym, 4.3 / 2, 16),
        circle_poly( 7.5, ym, 4.3 / 2, 16),
    ]
    base = extrude_polygon(base_plate, z_base, z_base + 5.05, bolt_holes, axis="z")

    # Smooth wide-rooted curved apple scoop (Z = 98..156 mm), no sharp stress neck!
    profile_upper = [
        [ym - 7.5, z_base + 5.0],
        [ym + 8.5, z_base + 5.0],
    ]
    for y_in, z in zip(y_arc_in, z_arc):
        profile_upper.append([y_in + 8.5, z])
    profile_upper.append([y_arc_in[-1] + 4.0, 157.0])
    profile_upper.append([y_arc_in[-1] + 0.5, 156.0])
    for idx_pt in range(len(z_arc) - 1, -1, -1):
        y_in = y_arc_in[idx_pt]
        z = z_arc[idx_pt]
        rib = -0.6 if (idx_pt % 2 == 1 and 2 <= idx_pt <= len(z_arc) - 3) else 0.0
        profile_upper.append([y_in + rib, z])
    profile_upper.append([ym - 7.5, z_base + 9.0])

    upper = extrude_polygon(np.asarray(profile_upper, dtype=float), -13.5, 13.5, [], axis="x")

    mesh, vol = combine_meshes([base, upper])
    if side < 0:
        mesh.rotate(np.diag([-1.0, -1.0, 1.0]), center=(0.0, 0.0, 0.0))
        mesh.compute_vertex_normals()
    return mesh, vol


def build_hardware_visuals():
    """Visual reference parts (NOT 3D printed): NEMA 17 + Emm42_V5.0, 2x Ø6 steel rods, 4x LM6UU bearings."""
    body = extrude_polygon(rounded_rect_poly(-21.15, -21.15, 21.15, 21.15, r=3.0, segs=4), 22.0, 50.0, [], axis="z")
    driver = extrude_polygon(rounded_rect_poly(-20.5, -20.5, 20.5, 20.5, r=2.0, segs=4), 10.0, 22.0, [], axis="z")
    spigot = extrude_polygon(circle_poly(0, 0, 11.0, 24), 50.0, 52.0, [], axis="z")
    shaft = extrude_polygon(circle_poly(0, 0, 2.5, 20), 52.0, 72.0, [], axis="z")
    shaft_all, _ = combine_meshes([spigot, shaft])

    # Two Ø6 mm x 140 mm chrome steel guide rods at X = ±19 mm, Z = 82 mm
    rod_l = extrude_polygon(circle_poly(ROD_Z, +ROD_X, ROD_D / 2, 20), -70.0, 70.0, [], axis="y")
    rod_r = extrude_polygon(circle_poly(ROD_Z, -ROD_X, ROD_D / 2, 20), -70.0, 70.0, [], axis="y")
    rods, _ = combine_meshes([rod_l, rod_r])

    # Four LM6UU linear bearings (Ø12 OD x Ø6 ID x 19 mm long) inside the two saddles
    brgs = []
    for sy in (-1, 1):
        yc = sy * Y_MOUNT_MID
        for sx in (-1, 1):
            ring = extrude_polygon(circle_poly(ROD_Z, sx * ROD_X, 6.0, 20),
                                   yc - 9.5, yc + 9.5,
                                   [circle_poly(ROD_Z, sx * ROD_X, 3.05, 16)], axis="y")
            brgs.append(ring)
    bearings, _ = combine_meshes(brgs)
    return body, driver, shaft_all, rods, bearings


SCAD_SOURCE = r"""// RM65-6FB 步进电机平行两指苹果夹爪 V2（双 Ø6 镀铬光轴 + LM6UU + 对称居中马鞍版）
// 单位: mm | 坐标系: Z=0 为 RM65-6FB 末端法兰平面，+Z 为夹爪伸出方向
// 结构亮点: 导向与传动彻底分离——夹持力产生的倾覆弯矩与扭转力 100% 由两根跨距 38 mm 的 Ø6 硬化钢光轴承担！
// 适配电机: 淘宝 张大头 Emm42_V5.0 (或 ZDT_X42S) + 42-28 闭环步进一体机 (NEMA 17, 24V, RS485)

$fn = 48;

flange_pcd      = 49.0;   // RM65-6FB 官方分度圆 Ø49 mm (6x M4)
flange_m4_d     = 4.4;
flange_cbore_d  = 8.0;
flange_thick    = 8.0;
mount_x         = 23.0;
mount_y         = 28.0;
nema_bolt       = 31.0;   // NEMA 17 标准 31x31 mm M3
nema_pilot_d    = 22.6;
motor_bay_h     = 42.0;   // 适配 42-23 / 42-28 + Emm42_V5.0 (若用 42-34 改为 48)

gearbox_x       = 56.0;
gearbox_y       = 144.0;  // 内净跨距 132 mm (Y ∈ [-66, +66])
rod_x           = 19.0;   // 双 Ø6 mm 光轴中心距 38 mm
rod_z           = 82.0;   // 光轴中心高度
rod_d           = 6.15;   // Ø6 光轴插孔公差
lm6uu_od        = 12.15;  // LM6UU (6x12x19) 直线轴承外径公差

module rounded_rect(w, l, h, r) {
    linear_extrude(h) offset(r=r) offset(delta=-r) square([w, l], center=true);
}

module part_01_flange_base() {
    difference() {
        rounded_rect(59.0, 68.0, flange_thick, 9.5);
        translate([0, 0, -1]) cylinder(d=16.0, h=flange_thick+2);
        for (a = [0:60:300])
            rotate([0, 0, a]) translate([flange_pcd/2, 0, 0]) {
                translate([0, 0, -1]) cylinder(d=flange_m4_d, h=flange_thick+2);
                translate([0, 0, 3.8]) cylinder(d=flange_cbore_d, h=flange_thick);
            }
        for (sx = [-1, 1], sy = [-1, 1])
            translate([sx*mount_x, sy*mount_y, 0]) {
                translate([0, 0, -1]) cylinder(d=flange_m4_d, h=flange_thick+2);
                translate([0, 0, -0.1]) cylinder(d=flange_cbore_d, h=3.9);
            }
    }
}

color("SlateGray") part_01_flange_base();
"""


def make_mat(rgb, metallic=0.1, roughness=0.45, alpha=1.0):
    return dict(rgb=np.asarray(rgb, dtype=float), metallic=metallic, roughness=roughness, alpha=alpha)


def render_view(geoms, eye, target, up, width=900, height=720, bg=(0.94, 0.96, 0.98, 1.0)) -> Image.Image:
    eye = np.asarray(eye, dtype=float)
    target = np.asarray(target, dtype=float)
    up = np.asarray(up, dtype=float)
    fwd = target - eye
    fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, up)
    right /= np.linalg.norm(right)
    cam_up = np.cross(right, fwd)

    scene = o3d.t.geometry.RaycastingScene()
    mats = []
    for _, mesh, mat in geoms:
        tmesh = o3d.t.geometry.TriangleMesh.from_legacy(mesh)
        gid = scene.add_triangles(tmesh)
        while len(mats) <= gid:
            mats.append(None)
        mats[gid] = mat

    fov = math.radians(34.0)
    aspect = width / height
    hh = math.tan(fov / 2.0)
    hw = hh * aspect

    u = np.linspace(-hw, hw, width, dtype=np.float32)
    v = np.linspace(hh, -hh, height, dtype=np.float32)
    uu, vv = np.meshgrid(u, v)
    dirs = (fwd[None, None, :] + uu[:, :, None] * right[None, None, :] + vv[:, :, None] * cam_up[None, None, :])
    dirs /= np.linalg.norm(dirs, axis=2, keepdims=True)
    orig = np.broadcast_to(eye.astype(np.float32), dirs.shape)
    rays = np.concatenate((orig, dirs.astype(np.float32)), axis=2)

    ans = scene.cast_rays(o3d.core.Tensor(rays))
    t_hit = ans["t_hit"].numpy()
    gids = ans["geometry_ids"].numpy()
    normals = ans["primitive_normals"].numpy()

    hit = np.isfinite(t_hit)
    img = np.empty((height, width, 3), dtype=np.float32)
    img[:] = bg[:3]

    if np.any(hit):
        h_pts = orig[hit] + t_hit[hit, None] * dirs[hit]
        h_n = normals[hit]
        h_v = -dirs[hit]
        flip = np.sum(h_n * h_v, axis=1) < 0
        h_n[flip] *= -1.0
        h_n /= np.maximum(np.linalg.norm(h_n, axis=1, keepdims=True), 1e-8)

        l_key = (0.55 * right + 0.65 * cam_up - 0.52 * fwd)
        l_key /= np.linalg.norm(l_key)
        l_fill = (-0.70 * right + 0.30 * cam_up - 0.65 * fwd)
        l_fill /= np.linalg.norm(l_fill)
        l_rim = (0.15 * right - 0.50 * cam_up + 0.85 * fwd)
        l_rim /= np.linalg.norm(l_rim)

        sh_orig = (h_pts + 0.15 * h_n).astype(np.float32)
        sh_dir = np.broadcast_to(l_key.astype(np.float32), sh_orig.shape)
        sh_rays = np.concatenate((sh_orig, sh_dir), axis=1)
        sh_hit = np.isfinite(scene.cast_rays(o3d.core.Tensor(sh_rays))["t_hit"].numpy())
        vis = np.where(sh_hit, 0.42, 1.0)

        h_gid = gids[hit]
        base = np.zeros((len(h_gid), 3), dtype=np.float32)
        spec_w = np.zeros(len(h_gid), dtype=np.float32)
        shin = np.zeros(len(h_gid), dtype=np.float32)
        for gid, mat in enumerate(mats):
            if mat is None:
                continue
            m = h_gid == gid
            if np.any(m):
                base[m] = mat["rgb"]
                spec_w[m] = 0.18 + 0.50 * mat["metallic"]
                shin[m] = 12.0 + 48.0 * (1.0 - mat["roughness"])

        nd_key = np.clip(h_n @ l_key, 0.0, 1.0) * vis
        nd_fill = np.clip(h_n @ l_fill, 0.0, 1.0)
        nd_rim = np.clip(h_n @ l_rim, 0.0, 1.0)
        h_half = l_key[None, :] + h_v
        h_half /= np.maximum(np.linalg.norm(h_half, axis=1, keepdims=True), 1e-8)
        spec = (np.clip(np.sum(h_n * h_half, axis=1), 0.0, 1.0) ** shin) * spec_w * vis

        color = base * (0.28 + 0.62 * nd_key[:, None] + 0.24 * nd_fill[:, None] + 0.10 * nd_rim[:, None]) + spec[:, None]
        img[hit] = np.clip(color, 0.0, 1.0)

    return Image.fromarray(np.rint(img * 255.0).astype(np.uint8))


def load_font(size: int, bold: bool = False):
    for p in (
        r"C:\Windows\Fonts\msyhbd.ttc" if bold else r"C:\Windows\Fonts\msyh.ttc",
        r"C:\Windows\Fonts\simhei.ttf",
        r"C:\Windows\Fonts\arial.ttf",
    ):
        if Path(p).exists():
            try:
                return ImageFont.truetype(p, size)
            except Exception:
                pass
    return ImageFont.load_default()


def shift_mesh(m: o3d.geometry.TriangleMesh, dxyz) -> o3d.geometry.TriangleMesh:
    c = o3d.geometry.TriangleMesh(m)
    c.translate(np.asarray(dxyz, dtype=float))
    return c


def load_rm65_wrist_and_d435_mm():
    model = json.loads((RM65_ASSETS / "model.json").read_text(encoding="utf-8"))
    spec = model["wrist_assembly"]
    ascii_glb = SCRATCH_DIR / "d435_wrist_tmp.glb"
    if not ascii_glb.exists():
        shutil.copy2(RM65_ASSETS / spec["file"], ascii_glb)
    asm = o3d.io.read_triangle_model(str(ascii_glb))
    flange_from_asset = np.asarray(spec["flange_from_asset"])
    color_from_asset = np.asarray(spec["color_from_asset"])
    flange_from_color = np.asarray(model["T_flange_from_color"])
    out = []
    for idx, part in enumerate(asm.meshes):
        m = o3d.geometry.TriangleMesh(part.mesh)
        if part.mesh_name in set(spec["flange_parts"]):
            T = flange_from_asset
            mat = make_mat((0.72, 0.76, 0.80), metallic=0.35, roughness=0.40)
        else:
            T = flange_from_color @ color_from_asset
            mat = make_mat((0.20, 0.24, 0.30), metallic=0.25, roughness=0.50)
        m.transform(T)
        m.scale(1000.0, center=(0.0, 0.0, 0.0))
        m.compute_vertex_normals()
        out.append((f"rm65_wrist_{idx}", m, mat))
    return out


def make_apple_mesh(radius=40.0, center=(0.0, 0.0, TCP_Z)) -> o3d.geometry.TriangleMesh:
    s = o3d.geometry.TriangleMesh.create_sphere(radius=radius, resolution=32)
    v = np.asarray(s.vertices)
    r_yz = np.hypot(v[:, 1], v[:, 2]) / radius
    v[:, 0] *= 0.90 + 0.08 * (r_yz ** 2)
    s.vertices = o3d.utility.Vector3dVector(v)
    s.translate(np.asarray(center, dtype=float))
    s.compute_vertex_normals()
    return s


def main():
    STL_DIR.mkdir(parents=True, exist_ok=True)
    SCRATCH_DIR.mkdir(parents=True, exist_ok=True)

    print("Building V2 Dual-Rod Centered-Saddle CAD parts...")
    p01, v01 = build_part_01_flange_base()
    p02, v02 = build_part_02_motor_gearbox_body()
    p03, v03 = build_part_03_gearbox_rail_cover()
    p04, v04 = build_part_04_pinion_gear()
    p05_l, v05 = build_part_05_rack_saddle(side=+1)
    p05_r, _   = build_part_05_rack_saddle(side=-1)
    p06_l, v06 = build_part_06_apple_finger(side=+1)
    p06_r, _   = build_part_06_apple_finger(side=-1)

    parts_to_export = [
        ("01_rm65_flange_base.stl", p01, v01),
        ("02_motor_gearbox_body.stl", p02, v02),
        ("03_gearbox_rail_cover.stl", p03, v03),
        ("04_pinion_gear_m15_z16.stl", p04, v04),
        ("05_rack_saddle_x2.stl", p05_l, v05),
        ("06_apple_finger_curved_x2.stl", p06_l, v06),
    ]

    # Clean out old V1 STL names so the STL folder stays 100% clean
    for old_name in ("03_gearbox_top_cover.stl", "05_rack_carriage_x2.stl"):
        old_p = STL_DIR / old_name
        if old_p.exists():
            old_p.unlink()

    print("\n=== V2 CAD Geometry Verification ===")
    total_vol_cm3 = 0.0
    for fname, mesh, vol_cm3 in parts_to_export:
        tmp_stl = SCRATCH_DIR / fname
        o3d.io.write_triangle_mesh(str(tmp_stl), mesh)
        shutil.copy2(tmp_stl, STL_DIR / fname)
        bb = mesh.get_axis_aligned_bounding_box()
        ext = bb.get_extent()
        em = mesh.is_edge_manifold()
        qty = 2 if "_x2" in fname else 1
        total_vol_cm3 += vol_cm3 * qty
        print(f"  {fname:32s} | sub-solids=watertight manifold={em} | "
              f"size={ext[0]:.1f}x{ext[1]:.1f}x{ext[2]:.1f} mm | vol={vol_cm3:.1f} cm3 (x{qty})")

    est_print_g = total_vol_cm3 * 1.27 * 0.55
    # Rods (2x Ø6x140mm steel ~62g) + 4x LM6UU (~28g) + screws (~35g) + 42-28 motor (~210g)
    print(f"Total printed volume: {total_vol_cm3:.1f} cm3 -> Est. PETG: ~{est_print_g:.0f} g "
          f"(+ 42-28 ~210 g + 2xØ6 rods & 4xLM6UU ~90 g + screws ~35 g => Total ~{est_print_g+335:.0f} g)")

    (OUT_DIR / "rm65_apple_gripper.scad").write_text(SCAD_SOURCE, encoding="utf-8")

    mat_flange = make_mat((0.20, 0.25, 0.32), metallic=0.15, roughness=0.45)
    mat_body   = make_mat((0.92, 0.94, 0.96), metallic=0.05, roughness=0.42)
    mat_lid    = make_mat((0.80, 0.85, 0.90), metallic=0.08, roughness=0.45)
    mat_gear   = make_mat((0.06, 0.56, 0.55), metallic=0.10, roughness=0.38)
    mat_rack   = make_mat((0.14, 0.44, 0.72), metallic=0.08, roughness=0.42)
    mat_finger = make_mat((0.92, 0.45, 0.14), metallic=0.05, roughness=0.48)
    mat_motor  = make_mat((0.15, 0.16, 0.18), metallic=0.45, roughness=0.35)
    mat_driver = make_mat((0.12, 0.42, 0.26), metallic=0.20, roughness=0.40)
    mat_steel  = make_mat((0.82, 0.85, 0.88), metallic=0.90, roughness=0.18)
    mat_brg    = make_mat((0.55, 0.58, 0.63), metallic=0.80, roughness=0.28)
    mat_apple  = make_mat((0.82, 0.14, 0.12), metallic=0.02, roughness=0.35)

    m_body, m_drv, m_shaft, rods, bearings = build_hardware_visuals()
    wrist_geoms = load_rm65_wrist_and_d435_mm()
    apple = make_apple_mesh(40.0, (0.0, 0.0, TCP_Z))

    p04_view = o3d.geometry.TriangleMesh(p04)
    ht = math.pi / Z_TEETH
    p04_view.rotate(np.array([[math.cos(ht), -math.sin(ht), 0], [math.sin(ht), math.cos(ht), 0], [0, 0, 1]]), center=(0, 0, 0))
    p04_view.compute_vertex_normals()

    print("\nRendering V2 6-view engineering previews...")
    asm_geoms = [
        *wrist_geoms,
        ("p01", p01, mat_flange), ("p02", p02, mat_body), ("p03", p03, mat_lid),
        ("p04", p04_view, mat_gear), ("p05_l", p05_l, mat_rack), ("p05_r", p05_r, mat_rack),
        ("p06_l", p06_l, mat_finger), ("p06_r", p06_r, mat_finger),
        ("m_body", m_body, mat_motor), ("m_drv", m_drv, mat_driver),
        ("m_shaft", m_shaft, mat_steel), ("rods", rods, mat_steel), ("brgs", bearings, mat_brg),
        ("apple", apple, mat_apple),
    ]
    img_asm = render_view(asm_geoms, eye=[280, -300, 185], target=[-10, 0, 62], up=[0, 0, 1], width=1080, height=820)

    exp_geoms = [
        ("p01", shift_mesh(p01, [0, 0, -34]), mat_flange),
        ("m_drv", shift_mesh(m_drv, [0, 0, -10]), mat_driver),
        ("m_body", shift_mesh(m_body, [0, 0, -10]), mat_motor),
        ("m_shaft", shift_mesh(m_shaft, [0, 0, -10]), mat_steel),
        ("p02", p02, mat_body),
        ("p04", shift_mesh(p04_view, [0, 0, 14]), mat_gear),
        ("p03", shift_mesh(p03, [0, 0, 32]), mat_lid),
        ("rods", shift_mesh(rods, [0, 0, 48]), mat_steel),
        ("p05_l", shift_mesh(p05_l, [0, 20, 58]), mat_rack),
        ("p05_r", shift_mesh(p05_r, [0, -20, 58]), mat_rack),
        ("brgs", shift_mesh(bearings, [0, 0, 58]), mat_brg),
        ("p06_l", shift_mesh(p06_l, [0, 20, 82]), mat_finger),
        ("p06_r", shift_mesh(p06_r, [0, -20, 82]), mat_finger),
    ]
    img_exp = render_view(exp_geoms, eye=[365, -340, 225], target=[0, 0, 84], up=[0, 0, 1], width=1080, height=820)

    open_geoms = [
        ("p01", p01, mat_flange), ("p02", p02, mat_body), ("p03", p03, mat_lid),
        ("p04", p04_view, mat_gear), ("rods", rods, mat_steel),
        ("p05_l", shift_mesh(p05_l, [0, Y_DELTA_OPEN, 0]), mat_rack),
        ("p05_r", shift_mesh(p05_r, [0, -Y_DELTA_OPEN, 0]), mat_rack),
        ("p06_l", shift_mesh(p06_l, [0, Y_DELTA_OPEN, 0]), mat_finger),
        ("p06_r", shift_mesh(p06_r, [0, -Y_DELTA_OPEN, 0]), mat_finger),
        ("m_body", m_body, mat_motor), ("m_drv", m_drv, mat_driver), ("m_shaft", m_shaft, mat_steel),
        ("apple", apple, mat_apple),
    ]
    img_open = render_view(open_geoms, eye=[310, 0, 108], target=[0, 0, 88], up=[0, 0, 1], width=900, height=740)

    closed_geoms = [
        ("p01", p01, mat_flange), ("p02", p02, mat_body), ("p03", p03, mat_lid),
        ("p04", p04_view, mat_gear), ("rods", rods, mat_steel),
        ("p05_l", shift_mesh(p05_l, [0, Y_DELTA_CLOSED, 0]), mat_rack),
        ("p05_r", shift_mesh(p05_r, [0, -Y_DELTA_CLOSED, 0]), mat_rack),
        ("p06_l", shift_mesh(p06_l, [0, Y_DELTA_CLOSED, 0]), mat_finger),
        ("p06_r", shift_mesh(p06_r, [0, -Y_DELTA_CLOSED, 0]), mat_finger),
        ("m_body", m_body, mat_motor), ("m_drv", m_drv, mat_driver), ("m_shaft", m_shaft, mat_steel),
    ]
    img_closed = render_view(closed_geoms, eye=[310, 0, 108], target=[0, 0, 88], up=[0, 0, 1], width=900, height=740)

    # Close-up of the V2 Dual-Rod Centered Saddle + Rack Transmission (showing zero torsion load path!)
    saddle_closeup = [
        ("p02", p02, mat_body), ("p03", p03, mat_lid), ("p04", p04_view, mat_gear),
        ("rods", rods, mat_steel), ("brgs", bearings, mat_brg),
        ("p05_l", p05_l, mat_rack), ("p05_r", p05_r, mat_rack),
        ("p06_l", p06_l, mat_finger), ("p06_r", p06_r, mat_finger),
    ]
    img_saddle = render_view(saddle_closeup, eye=[195, -165, 165], target=[0, 0, 92], up=[0, 0, 1], width=900, height=740)

    mesh_geoms = [
        ("p02", p02, mat_body), ("p04", p04_view, mat_gear),
        ("p05_l", p05_l, mat_rack), ("p05_r", p05_r, mat_rack),
        ("m_shaft", m_shaft, mat_steel),
    ]
    img_mesh = render_view(mesh_geoms, eye=[0.1, -0.1, 255], target=[0, 0, 62], up=[1, 0, 0], width=900, height=740)

    def make_sheet(panels, sheet_title: str, out_name: str):
        pw, ph = 900, 720
        pad, hdr = 24, 72
        cols = 2
        rows = (len(panels) + 1) // 2
        W = cols * pw + (cols + 1) * pad
        H = hdr + rows * ph + (rows + 1) * pad
        canvas = Image.new("RGB", (W, H), (245, 248, 252))
        draw = ImageDraw.Draw(canvas)
        f_title = load_font(30, bold=True)
        f_sub = load_font(20, bold=True)
        f_note = load_font(15, bold=False)

        draw.rectangle((0, 0, W, hdr), fill=(255, 255, 255))
        draw.line((0, hdr - 1, W, hdr - 1), fill=(216, 224, 234), width=2)
        draw.text((pad, hdr // 2), sheet_title, fill=(18, 32, 52), font=f_title, anchor="lm")

        for idx, (im, title, subtitle) in enumerate(panels):
            r, c = divmod(idx, cols)
            x0 = pad + c * (pw + pad)
            y0 = hdr + pad + r * (ph + pad)
            draw.rounded_rectangle((x0, y0, x0 + pw, y0 + ph), radius=14, fill=(255, 255, 255),
                                   outline=(210, 220, 232), width=2)
            im_fit = im.copy()
            im_fit.thumbnail((pw - 16, ph - 78), Image.Resampling.LANCZOS)
            ix = x0 + (pw - im_fit.width) // 2
            iy = y0 + 66 + (ph - 76 - im_fit.height) // 2
            canvas.paste(im_fit, (ix, iy))
            draw.text((x0 + 18, y0 + 24), title, fill=(16, 32, 54), font=f_sub, anchor="lm")
            draw.text((x0 + 18, y0 + 48), subtitle, fill=(85, 102, 122), font=f_note, anchor="lm")

        canvas.save(ART_DIR / out_name, quality=95)
        canvas.save(OUT_DIR / out_name, quality=95)
        print("Saved preview:", OUT_DIR / out_name)

    make_sheet(
        [
            (img_asm, "1. V2 整机装配（双 Ø6 钢光轴 + 居中马鞍滑块 + D435）",
             "夹指居中 X=0 跨坐双钢轴 · 消除偏心扭转 · 机身仍宽仅 56 mm 不遮挡相机"),
            (img_exp, "2. V2 爆炸分解图（导向与传动分离）",
             "下法兰 → 42 闭环步进 → 齿轮箱 → m=1.5 齿轮 → 导轨端座顶盖 → 双 Ø6 光轴 + 4×LM6UU 居中马鞍 → 弧形夹指"),
        ],
        "RM65-6FB 步进电机苹果夹爪 V2 · 双光轴零扭转架构装配预览",
        "rm65_stepper_gripper_assembly.png",
    )

    make_sheet(
        [
            (img_open, "3. 全张开状态（开口 104 mm）",
             "滑块全程留在 ±66 mm 钢轴有效跨距内，轴承 100% 全支承不悬空"),
            (img_closed, "4. 全闭合状态（开口 44 mm）",
             "双马鞍中心相距 28 mm 零碰撞，可稳抓 Ø55 mm 小果"),
            (img_saddle, "5. 双光轴居中马鞍细部特写",
             "双 Ø6 镀铬钢轴（38 mm 跨距）+ 4×LM6UU 承担 100% 弯矩与扭转力"),
            (img_mesh, "6. 齿轮齿条纯推拉传动剖视",
             "齿条直连轴承座正下方，仅传递切向推拉力、不受夹指悬臂扭转"),
        ],
        "RM65-6FB 步进电机苹果夹爪 V2 · 双光轴承载、开合行程与齿轮啮合细节",
        "rm65_stepper_gripper_details.png",
    )


if __name__ == "__main__":
    main()


