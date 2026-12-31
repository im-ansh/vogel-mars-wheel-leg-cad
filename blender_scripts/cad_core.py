"""Dual-mode aerospace CAD geometry kernel for Blender (bpy/bmesh) and standalone trimesh.

When executed inside Blender (`blender -b -P ...`), uses native `bpy` and
`bmesh` mesh construction with multi-material Principled BSDF PBR shaders and
STL/OBJ exporters. When executed in standalone Python (without Blender), uses
`trimesh` + `numpy` to construct equivalent high-polygon watertight meshes,
material-split subparts, and colored `.obj`/`.stl` exports.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import trimesh
from trimesh.creation import box as tm_box
from trimesh.creation import cylinder as tm_cylinder
from trimesh.creation import icosphere as tm_icosphere
from trimesh.transformations import euler_matrix, translation_matrix

try:
    import bpy  # type: ignore
    HAS_BPY = True
except ImportError:
    HAS_BPY = False

# Named aerospace engineering materials: tag -> (RGBA uint8, metallic, roughness)
MATERIAL_PALETTE: Dict[str, Tuple[Tuple[int, int, int, int], float, float]] = {
    "titanium": ((158, 164, 174, 255), 0.88, 0.34),       # Ti-6Al-4V machined alloy
    "anodized": ((42, 49, 59, 255), 0.65, 0.40),          # MIL-A-8625 Type III hard anodize
    "chrome": ((218, 224, 232, 255), 0.96, 0.16),         # 17-4PH / hardened linear steel
    "bronze": ((198, 148, 68, 255), 0.88, 0.28),          # SAE 660 phosphor bronze nut/cage
    "copper": ((196, 114, 62, 255), 0.92, 0.25),          # Oxygen-free copper windings/busbar
    "gold_kapton": ((228, 174, 44, 255), 0.85, 0.24),     # Gold pins & Kapton foil heaters
    "pcb_emerald": ((24, 92, 58, 255), 0.12, 0.52),       # Polyimide aerospace PCB
    "silicon_ic": ((24, 27, 32, 255), 0.08, 0.58),        # Molded IC / elastomer isolators
    "bolt_dark": ((32, 36, 42, 255), 0.82, 0.36),         # Black-oxide socket cap screws
    "ceramic_white": ((226, 224, 214, 255), 0.05, 0.45),  # Alumina ceramic / silver leadframe
}


def _mat_rgba(mat_name: str, fallback: Sequence[int] | None = None) -> Tuple[int, int, int, int]:
    if mat_name in MATERIAL_PALETTE:
        return MATERIAL_PALETTE[mat_name][0]
    if fallback is not None:
        return (int(fallback[0]), int(fallback[1]), int(fallback[2]), int(fallback[3]))
    return MATERIAL_PALETTE["titanium"][0]


def _append_part(
    parts: List[trimesh.Trimesh],
    mesh: trimesh.Trimesh,
    mat_name: str,
    color_override: Sequence[int] | None = None,
) -> None:
    rgba = _mat_rgba(mat_name, color_override)
    mesh.visual.face_colors = np.tile(np.asarray(rgba, dtype=np.uint8), (len(mesh.faces), 1))
    mesh.metadata["mat_name"] = mat_name
    parts.append(mesh)


def make_transform(
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    euler_deg: Sequence[float] = (0.0, 0.0, 0.0),
) -> np.ndarray:
    """Create a 4x4 homogeneous transform from translation and XYZ Euler (deg)."""
    rx, ry, rz = [math.radians(a) for a in euler_deg]
    mat = euler_matrix(rx, ry, rz, axes="sxyz")
    mat[:3, 3] = np.asarray(pos, dtype=float)
    return mat


def add_box(
    parts: List[trimesh.Trimesh],
    size: Sequence[float],
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    euler_deg: Sequence[float] = (0.0, 0.0, 0.0),
    color: Sequence[int] = (158, 164, 174, 255),
    mat_name: str = "titanium",
) -> None:
    """Append a box (extents sx, sy, sz) transformed to pos/euler."""
    m = tm_box(extents=list(size))
    m.apply_transform(make_transform(pos, euler_deg))
    _append_part(parts, m, mat_name, color)


def add_chamfered_box(
    parts: List[trimesh.Trimesh],
    size: Sequence[float],
    chamfer: float = 0.003,
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    euler_deg: Sequence[float] = (0.0, 0.0, 0.0),
    color: Sequence[int] = (158, 164, 174, 255),
    mat_name: str = "titanium",
) -> None:
    """Append a CNC-chamfered billet rectangular block via convex hull of inset corners."""
    sx, sy, sz = [0.5 * float(v) for v in size]
    c = min(chamfer, 0.35 * min(sx, sy, sz))
    pts = []
    for dx in (-1, 1):
        for dy in (-1, 1):
            for dz in (-1, 1):
                pts.append([dx * (sx - c), dy * sy, dz * (sz - c)])
                pts.append([dx * sx, dy * (sy - c), dz * (sz - c)])
                pts.append([dx * (sx - c), dy * (sy - c), dz * sz])
    m = trimesh.convex.convex_hull(np.asarray(pts, dtype=float))
    m.apply_transform(make_transform(pos, euler_deg))
    _append_part(parts, m, mat_name, color)


def add_cylinder(
    parts: List[trimesh.Trimesh],
    radius: float,
    height: float,
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    euler_deg: Sequence[float] = (0.0, 0.0, 0.0),
    sections: int = 36,
    color: Sequence[int] = (158, 164, 174, 255),
    mat_name: str = "titanium",
) -> None:
    """Append a high-resolution cylinder aligned along local Z."""
    m = tm_cylinder(radius=float(radius), height=float(height), sections=sections)
    m.apply_transform(make_transform(pos, euler_deg))
    _append_part(parts, m, mat_name, color)


def add_tube(
    parts: List[trimesh.Trimesh],
    p1: Sequence[float],
    p2: Sequence[float],
    radius: float,
    sections: int = 24,
    color: Sequence[int] = (158, 164, 174, 255),
    mat_name: str = "titanium",
) -> None:
    """Append a cylindrical strut spanning p1 -> p2."""
    v1 = np.asarray(p1, dtype=float)
    v2 = np.asarray(p2, dtype=float)
    vec = v2 - v1
    length = float(np.linalg.norm(vec))
    if length < 1e-6:
        return
    mid = 0.5 * (v1 + v2)
    z_axis = np.array([0.0, 0.0, 1.0])
    dir_v = vec / length
    mat = trimesh.geometry.align_vectors(z_axis, dir_v)
    mat[:3, 3] = mid
    m = tm_cylinder(radius=float(radius), height=length, sections=sections)
    m.apply_transform(mat)
    _append_part(parts, m, mat_name, color)


def add_spline_cable(
    parts: List[trimesh.Trimesh],
    waypoints: Sequence[Sequence[float]],
    radius: float,
    sections: int = 12,
    samples: int = 36,
    mat_name: str = "anodized",
    boot_mat_name: str = "gold_kapton",
    clamp_indices: Sequence[int] = (),
) -> None:
    """Sweep a smooth 3D shielded wire harness along Catmull-Rom curve points."""
    pts = np.asarray(waypoints, dtype=float)
    if len(pts) < 2:
        return
    # Smooth quadratic/cubic polyline evaluation via parameter resampling + Gaussian smoothing
    t_raw = np.linspace(0.0, 1.0, len(pts))
    t_new = np.linspace(0.0, 1.0, samples)
    curve = np.column_stack([np.interp(t_new, t_raw, pts[:, k]) for k in range(3)])
    if len(pts) >= 3:
        for _ in range(3):
            smoothed = curve.copy()
            smoothed[1:-1] = 0.25 * curve[:-2] + 0.5 * curve[1:-1] + 0.25 * curve[2:]
            curve = smoothed

    verts: List[List[float]] = []
    faces: List[List[int]] = []
    prev_n = np.array([1.0, 0.0, 0.0])
    if abs(np.dot(curve[1] - curve[0], prev_n)) > 0.9 * np.linalg.norm(curve[1] - curve[0]):
        prev_n = np.array([0.0, 1.0, 0.0])

    for i in range(len(curve)):
        if i == 0:
            tan = curve[1] - curve[0]
        elif i == len(curve) - 1:
            tan = curve[-1] - curve[-2]
        else:
            tan = curve[i + 1] - curve[i - 1]
        tan = tan / max(1e-9, float(np.linalg.norm(tan)))
        # Parallel transport frame
        nrm = prev_n - np.dot(prev_n, tan) * tan
        n_norm = float(np.linalg.norm(nrm))
        if n_norm < 1e-6:
            nrm = np.cross(tan, np.array([0.0, 0.0, 1.0]))
            n_norm = float(np.linalg.norm(nrm))
            if n_norm < 1e-6:
                nrm = np.cross(tan, np.array([0.0, 1.0, 0.0]))
                n_norm = float(np.linalg.norm(nrm))
        nrm /= n_norm
        prev_n = nrm
        binrm = np.cross(tan, nrm)
        for j in range(sections):
            ang = 2.0 * math.pi * j / sections
            pt = curve[i] + radius * (math.cos(ang) * nrm + math.sin(ang) * binrm)
            verts.append(pt.tolist())

    for i in range(len(curve) - 1):
        b0 = i * sections
        b1 = (i + 1) * sections
        for j in range(sections):
            jn = (j + 1) % sections
            faces.append([b0 + j, b1 + j, b1 + jn])
            faces.append([b0 + j, b1 + jn, b0 + jn])

    # End caps
    c_start_idx = len(verts)
    verts.append(curve[0].tolist())
    c_end_idx = len(verts)
    verts.append(curve[-1].tolist())
    last_ring = (len(curve) - 1) * sections
    for j in range(sections):
        jn = (j + 1) % sections
        faces.append([c_start_idx, jn, j])
        faces.append([c_end_idx, last_ring + j, last_ring + jn])

    cable = trimesh.Trimesh(vertices=np.asarray(verts), faces=np.asarray(faces), process=True)
    _append_part(parts, cable, mat_name)

    # Terminal Kapton/anodized strain-relief boots + P-clamps
    for end_pt, next_pt in ((curve[0], curve[2]), (curve[-1], curve[-3])):
        tan = next_pt - end_pt
        length = float(np.linalg.norm(tan))
        if length > 1e-6:
            mat = trimesh.geometry.align_vectors([0, 0, 1], tan / length)
            mat[:3, 3] = end_pt + 0.35 * (next_pt - end_pt)
            boot = tm_cylinder(radius=radius * 1.45, height=max(radius * 2.2, 0.008), sections=16)
            boot.apply_transform(mat)
            _append_part(parts, boot, boot_mat_name)

    for idx in clamp_indices:
        k = max(1, min(len(curve) - 2, int(idx)))
        tan = curve[k + 1] - curve[k - 1]
        length = float(np.linalg.norm(tan))
        if length > 1e-6:
            mat = trimesh.geometry.align_vectors([0, 0, 1], tan / length)
            mat[:3, 3] = curve[k]
            clamp = tm_cylinder(radius=radius * 1.55, height=max(radius * 1.5, 0.005), sections=16)
            clamp.apply_transform(mat)
            _append_part(parts, clamp, "titanium")


def add_helical_acme_screw(
    parts: List[trimesh.Trimesh],
    core_radius: float,
    outer_radius: float,
    length: float,
    pitch: float,
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    sections_per_turn: int = 36,
    color: Sequence[int] = (218, 224, 232, 255),
    mat_name: str = "chrome",
) -> None:
    """Sweep an authentic trapezoidal ACME helical thread around a core shaft."""
    add_cylinder(parts, core_radius, length, pos=pos, sections=36, color=color, mat_name=mat_name)

    n_turns = max(1.0, (length - 2.0 * pitch) / pitch)
    total_steps = int(n_turns * sections_per_turn)
    z_start = -0.5 * length + pitch
    dtheta = 2.0 * math.pi / sections_per_turn
    dz_step = pitch / sections_per_turn

    hw_root = 0.36 * pitch
    hw_crest = 0.20 * pitch

    verts: List[List[float]] = []
    faces: List[List[int]] = []

    for i in range(total_steps + 1):
        ang = i * dtheta
        zc = z_start + i * dz_step
        ca, sa = math.cos(ang), math.sin(ang)
        r0 = core_radius * 0.96
        r1 = outer_radius
        verts.extend(
            [
                [r0 * ca, r0 * sa, zc - hw_root],
                [r1 * ca, r1 * sa, zc - hw_crest],
                [r1 * ca, r1 * sa, zc + hw_crest],
                [r0 * ca, r0 * sa, zc + hw_root],
            ]
        )

    for i in range(total_steps):
        b0 = 4 * i
        b1 = 4 * (i + 1)
        for k in range(4):
            kn = (k + 1) % 4
            faces.append([b0 + k, b0 + kn, b1 + kn])
            faces.append([b0 + k, b1 + kn, b1 + k])
    faces.append([0, 2, 1])
    faces.append([0, 3, 2])
    end_b = 4 * total_steps
    faces.append([end_b, end_b + 1, end_b + 2])
    faces.append([end_b, end_b + 2, end_b + 3])

    thread_mesh = trimesh.Trimesh(
        vertices=np.asarray(verts, dtype=float),
        faces=np.asarray(faces, dtype=np.int64),
        process=True,
    )
    thread_mesh.apply_transform(translation_matrix(pos))
    _append_part(parts, thread_mesh, mat_name, color)


def add_torus_ring(
    parts: List[trimesh.Trimesh],
    major_radius: float,
    minor_radius: float,
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    euler_deg: Sequence[float] = (0.0, 0.0, 0.0),
    major_seg: int = 44,
    minor_seg: int = 16,
    color: Sequence[int] = (198, 148, 68, 255),
    mat_name: str = "bronze",
) -> None:
    """Create a machined ring/torus (for gimbal rings, O-rings, connector knurls)."""
    verts = []
    faces = []
    for i in range(major_seg):
        theta = 2.0 * math.pi * i / major_seg
        ct, st = math.cos(theta), math.sin(theta)
        for j in range(minor_seg):
            phi = 2.0 * math.pi * j / minor_seg
            cp, sp = math.cos(phi), math.sin(phi)
            r = major_radius + minor_radius * cp
            verts.append([r * ct, r * st, minor_radius * sp])
    for i in range(major_seg):
        inext = (i + 1) % major_seg
        for j in range(minor_seg):
            jnext = (j + 1) % minor_seg
            v00 = i * minor_seg + j
            v01 = i * minor_seg + jnext
            v10 = inext * minor_seg + j
            v11 = inext * minor_seg + jnext
            faces.append([v00, v10, v11])
            faces.append([v00, v11, v01])
    m = trimesh.Trimesh(vertices=np.asarray(verts), faces=np.asarray(faces), process=True)
    m.apply_transform(make_transform(pos, euler_deg))
    _append_part(parts, m, mat_name, color)


def add_hollow_ring(
    parts: List[trimesh.Trimesh],
    inner_radius: float,
    outer_radius: float,
    height: float,
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    euler_deg: Sequence[float] = (0.0, 0.0, 0.0),
    sections: int = 44,
    mat_name: str = "anodized",
) -> None:
    """Create a solid-walled cylindrical collar or bearing race ring centered at origin."""
    hz = 0.5 * float(height)
    verts: List[List[float]] = []
    faces: List[List[int]] = []
    for i in range(sections):
        ang = 2.0 * math.pi * i / sections
        ca, sa = math.cos(ang), math.sin(ang)
        verts.extend(
            [
                [inner_radius * ca, inner_radius * sa, -hz],
                [outer_radius * ca, outer_radius * sa, -hz],
                [outer_radius * ca, outer_radius * sa, hz],
                [inner_radius * ca, inner_radius * sa, hz],
            ]
        )
    for i in range(sections):
        inext = (i + 1) % sections
        b0, b1 = 4 * i, 4 * inext
        for k in range(4):
            kn = (k + 1) % 4
            faces.append([b0 + k, b0 + kn, b1 + kn])
            faces.append([b0 + k, b1 + kn, b1 + k])
    m = trimesh.Trimesh(vertices=np.asarray(verts), faces=np.asarray(faces), process=True)
    m.apply_transform(make_transform(pos, euler_deg))
    _append_part(parts, m, mat_name)


def add_spur_gear(
    parts: List[trimesh.Trimesh],
    pitch_radius: float,
    num_teeth: int,
    thickness: float,
    bore_radius: float = 0.0,
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    euler_deg: Sequence[float] = (0.0, 0.0, 0.0),
    mat_name: str = "chrome",
    tooth_depth_scale: float = 1.0,
) -> None:
    """Generate a machined external spur gear / flexspline toothed ring."""
    tooth_h = tooth_depth_scale * (2.15 * pitch_radius / max(8, num_teeth))
    r_root = pitch_radius - 0.52 * tooth_h
    r_tip = pitch_radius + 0.48 * tooth_h
    hub_r = max(bore_radius, r_root * 0.78)
    add_hollow_ring(parts, hub_r, r_root * 1.01, thickness, pos=pos, euler_deg=euler_deg, sections=max(24, num_teeth), mat_name=mat_name)

    t_base = make_transform(pos, euler_deg)
    tw = 0.48 * (2.0 * math.pi * pitch_radius / num_teeth)
    for k in range(num_teeth):
        ang = 2.0 * math.pi * k / num_teeth
        ca, sa = math.cos(ang), math.sin(ang)
        rc = 0.5 * (r_root + r_tip)
        # Trapezoidal tapered tooth
        pts = np.array(
            [
                [-0.52 * tw, r_root * 0.96, -0.5 * thickness],
                [0.52 * tw, r_root * 0.96, -0.5 * thickness],
                [0.34 * tw, r_tip, -0.5 * thickness],
                [-0.34 * tw, r_tip, -0.5 * thickness],
                [-0.52 * tw, r_root * 0.96, 0.5 * thickness],
                [0.52 * tw, r_root * 0.96, 0.5 * thickness],
                [0.34 * tw, r_tip, 0.5 * thickness],
                [-0.34 * tw, r_tip, 0.5 * thickness],
            ],
            dtype=float,
        )
        t_rot = euler_matrix(0.0, 0.0, ang - 0.5 * math.pi, axes="sxyz")
        m = trimesh.convex.convex_hull(pts)
        m.apply_transform(t_base @ t_rot)
        _append_part(parts, m, mat_name)
    _ = rc  # silence unused warning cleanly


def add_internal_ring_gear(
    parts: List[trimesh.Trimesh],
    inner_pitch_radius: float,
    outer_radius: float,
    num_teeth: int,
    thickness: float,
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    euler_deg: Sequence[float] = (0.0, 0.0, 0.0),
    mat_name: str = "anodized",
) -> None:
    """Generate a machined internal ring gear (planetary outer ring / harmonic circular spline)."""
    tooth_h = 2.05 * inner_pitch_radius / max(10, num_teeth)
    r_root = inner_pitch_radius + 0.52 * tooth_h
    r_tip = inner_pitch_radius - 0.45 * tooth_h
    add_hollow_ring(parts, r_root * 0.99, outer_radius, thickness, pos=pos, euler_deg=euler_deg, sections=max(32, num_teeth), mat_name=mat_name)

    t_base = make_transform(pos, euler_deg)
    tw = 0.46 * (2.0 * math.pi * inner_pitch_radius / num_teeth)
    for k in range(num_teeth):
        ang = 2.0 * math.pi * k / num_teeth
        pts = np.array(
            [
                [-0.50 * tw, r_root * 1.03, -0.5 * thickness],
                [0.50 * tw, r_root * 1.03, -0.5 * thickness],
                [0.32 * tw, r_tip, -0.5 * thickness],
                [-0.32 * tw, r_tip, -0.5 * thickness],
                [-0.50 * tw, r_root * 1.03, 0.5 * thickness],
                [0.50 * tw, r_root * 1.03, 0.5 * thickness],
                [0.32 * tw, r_tip, 0.5 * thickness],
                [-0.32 * tw, r_tip, 0.5 * thickness],
            ],
            dtype=float,
        )
        t_rot = euler_matrix(0.0, 0.0, ang - 0.5 * math.pi, axes="sxyz")
        m = trimesh.convex.convex_hull(pts)
        m.apply_transform(t_base @ t_rot)
        _append_part(parts, m, mat_name)


def add_bearing_assembly(
    parts: List[trimesh.Trimesh],
    inner_r: float,
    outer_r: float,
    width: float,
    num_balls: int = 12,
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    euler_deg: Sequence[float] = (0.0, 0.0, 0.0),
    cage_mat: str = "bronze",
    ball_mat: str = "chrome",
    race_mat: str = "anodized",
) -> None:
    """Create a deep-groove angular-contact bearing with visible raceways, brass cage & balls."""
    pitch_r = 0.5 * (inner_r + outer_r)
    ball_r = 0.34 * (outer_r - inner_r)
    race_thick = 0.24 * (outer_r - inner_r)
    add_hollow_ring(parts, inner_r, inner_r + race_thick, width, pos=pos, euler_deg=euler_deg, sections=36, mat_name=race_mat)
    add_hollow_ring(parts, outer_r - race_thick, outer_r, width, pos=pos, euler_deg=euler_deg, sections=36, mat_name=race_mat)
    # Recessed brass ball retainer ring slightly proud on front side
    add_torus_ring(parts, pitch_r, ball_r * 0.42, pos=pos, euler_deg=euler_deg, major_seg=32, minor_seg=10, mat_name=cage_mat)

    t_base = make_transform(pos, euler_deg)
    for k in range(num_balls):
        ang = 2.0 * math.pi * k / num_balls
        bx = pitch_r * math.cos(ang)
        by = pitch_r * math.sin(ang)
        sph = tm_icosphere(subdivisions=1, radius=ball_r)
        sph.apply_transform(t_base @ translation_matrix([bx, by, 0.0]))
        _append_part(parts, sph, ball_mat)


def add_socket_bolt(
    parts: List[trimesh.Trimesh],
    radius: float,
    head_height: float,
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    euler_deg: Sequence[float] = (0.0, 0.0, 0.0),
    mat_name: str = "bolt_dark",
    washer_mat: str = "chrome",
) -> None:
    """Add an ISO 4762 socket-head cap screw with chamfered crown and stainless washer."""
    t_base = make_transform(pos, euler_deg)
    washer = tm_cylinder(radius=radius * 1.45, height=max(0.0008, head_height * 0.22), sections=16)
    washer.apply_transform(t_base @ translation_matrix([0.0, 0.0, -0.45 * head_height]))
    _append_part(parts, washer, washer_mat)

    head = tm_cylinder(radius=radius, height=head_height, sections=16)
    head.apply_transform(t_base)
    _append_part(parts, head, mat_name)

    cap = tm_cylinder(radius=radius * 0.62, height=head_height * 0.35, sections=6)
    cap.apply_transform(t_base @ translation_matrix([0.0, 0.0, 0.45 * head_height]))
    _append_part(parts, cap, washer_mat)


def add_hex_nut(
    parts: List[trimesh.Trimesh],
    flat_radius: float,
    height: float,
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    euler_deg: Sequence[float] = (0.0, 0.0, 0.0),
    mat_name: str = "chrome",
) -> None:
    """Append a 6-sided machined hex lock nut."""
    add_cylinder(parts, flat_radius, height, pos=pos, euler_deg=euler_deg, sections=6, mat_name=mat_name)


def add_bolt_circle(
    parts: List[trimesh.Trimesh],
    bolt_circle_radius: float,
    num_bolts: int,
    bolt_radius: float,
    bolt_height: float,
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    euler_deg: Sequence[float] = (0.0, 0.0, 0.0),
    color: Sequence[int] = (32, 36, 42, 255),
    mat_name: str = "bolt_dark",
) -> None:
    """Add socket-head cap screws arranged on a flange bolt circle."""
    t_base = make_transform(pos, euler_deg)
    for k in range(num_bolts):
        ang = 2.0 * math.pi * k / num_bolts
        bx = bolt_circle_radius * math.cos(ang)
        by = bolt_circle_radius * math.sin(ang)
        m = tm_cylinder(radius=bolt_radius, height=bolt_height, sections=12)
        m.apply_transform(t_base @ translation_matrix([bx, by, 0.0]))
        _append_part(parts, m, mat_name, color)


def add_connector_pins(
    parts: List[trimesh.Trimesh],
    rows: int,
    cols: int,
    pitch_x: float,
    pitch_y: float,
    pin_radius: float,
    pin_length: float,
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    euler_deg: Sequence[float] = (0.0, 0.0, 0.0),
    mat_name: str = "gold_kapton",
) -> None:
    """Populate a rectangular/staggered matrix of gold aerospace contact pins."""
    t_base = make_transform(pos, euler_deg)
    for r in range(rows):
        for c in range(cols):
            ox = (c - 0.5 * (cols - 1)) * pitch_x
            oy = (r - 0.5 * (rows - 1)) * pitch_y
            p = tm_cylinder(radius=pin_radius, height=pin_length, sections=8)
            p.apply_transform(t_base @ translation_matrix([ox, oy, 0.0]))
            _append_part(parts, p, mat_name)


def add_ic_package(
    parts: List[trimesh.Trimesh],
    body_size: Sequence[float],
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    euler_deg: Sequence[float] = (0.0, 0.0, 0.0),
    pins_per_side: int = 8,
    body_mat: str = "silicon_ic",
    pin_mat: str = "ceramic_white",
) -> None:
    """Create a surface-mount QFP/SOIC semiconductor package with discrete metallic leads."""
    add_chamfered_box(parts, body_size, chamfer=min(body_size) * 0.15, pos=pos, euler_deg=euler_deg, mat_name=body_mat)
    sx, sy, sz = body_size
    t_base = make_transform(pos, euler_deg)
    for side in (-1.0, 1.0):
        for i in range(pins_per_side):
            px = (i - 0.5 * (pins_per_side - 1)) * (sx * 0.84 / max(1, pins_per_side))
            lead = tm_box(extents=[sx * 0.055, sy * 0.24, sz * 0.36])
            lead.apply_transform(t_base @ translation_matrix([px, side * (0.5 * sy + 0.06 * sy), -0.32 * sz]))
            _append_part(parts, lead, pin_mat)


def _get_or_create_bpy_material(mat_name: str):
    """Create or fetch a Blender Principled BSDF PBR material matching MATERIAL_PALETTE."""
    if not HAS_BPY:
        return None
    existing = bpy.data.materials.get(mat_name)
    if existing is not None:
        return existing
    rgba_u8, metallic, roughness = MATERIAL_PALETTE.get(mat_name, MATERIAL_PALETTE["titanium"])
    mat = bpy.data.materials.new(name=mat_name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf is not None:
        bsdf.inputs["Base Color"].default_value = (
            rgba_u8[0] / 255.0,
            rgba_u8[1] / 255.0,
            rgba_u8[2] / 255.0,
            1.0,
        )
        bsdf.inputs["Metallic"].default_value = float(metallic)
        bsdf.inputs["Roughness"].default_value = float(roughness)
    return mat


def export_assembly(
    parts: List[trimesh.Trimesh],
    out_stem: Path,
    blender_obj_name: str = "CADAssembly",
) -> Tuple[Path, Path, int, Dict[str, str]]:
    """Export unified STL/OBJ + per-material subpart STLs (+ Blender multi-material mesh if bpy)."""
    out_stem.parent.mkdir(parents=True, exist_ok=True)
    subparts_dir = out_stem.parent / "subparts"
    subparts_dir.mkdir(parents=True, exist_ok=True)

    # Clean stale subparts for this stem before re-exporting
    for stale in subparts_dir.glob(f"{out_stem.name}__*.stl"):
        stale.unlink()

    grouped: Dict[str, List[trimesh.Trimesh]] = {}
    for p in parts:
        mtag = str(p.metadata.get("mat_name", "titanium"))
        grouped.setdefault(mtag, []).append(p)

    subpart_files: Dict[str, str] = {}
    for mtag, bucket in grouped.items():
        merged = trimesh.util.concatenate(bucket)
        sp_path = subparts_dir / f"{out_stem.name}__{mtag}.stl"
        merged.export(sp_path)
        subpart_files[mtag] = f"subparts/{sp_path.name}"

    combined = trimesh.util.concatenate(parts)
    stl_path = out_stem.with_suffix(".stl")
    obj_path = out_stem.with_suffix(".obj")
    combined.export(stl_path)
    combined.export(obj_path)

    if HAS_BPY:
        mesh_data = bpy.data.meshes.new(blender_obj_name)
        mesh_data.from_pydata(
            combined.vertices.tolist(),
            [],
            combined.faces.tolist(),
        )
        mat_order = list(grouped.keys())
        mat_index_by_tag = {tag: idx for idx, tag in enumerate(mat_order)}
        for tag in mat_order:
            mesh_data.materials.append(_get_or_create_bpy_material(tag))
        # Assign per-polygon material slot index accurately
        face_offset = 0
        for p in parts:
            mtag = str(p.metadata.get("mat_name", "titanium"))
            midx = mat_index_by_tag[mtag]
            n_faces = len(p.faces)
            for f_i in range(face_offset, face_offset + n_faces):
                mesh_data.polygons[f_i].material_index = midx
            face_offset += n_faces

        mesh_data.update()
        obj = bpy.data.objects.new(blender_obj_name, mesh_data)
        bpy.context.collection.objects.link(obj)
        bpy.context.view_layer.objects.active = obj
        obj.select_set(True)
        bpy.ops.object.shade_smooth()

    return stl_path, obj_path, int(len(combined.faces)), subpart_files
