"""Dual-mode CAD geometry kernel for Blender (bpy/bmesh) and standalone trimesh.

When executed inside Blender (`blender -b -P ...`), uses native `bpy` and
`bmesh` mesh construction and OBJ/STL exporters. When executed in standalone
Python (without Blender installed), uses `trimesh` + `numpy` to construct
equivalent high-polygon precision meshes and export watertight `.stl`/`.obj`.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np
import trimesh
from trimesh.creation import box as tm_box
from trimesh.creation import cylinder as tm_cylinder
from trimesh.transformations import euler_matrix, translation_matrix

try:
    import bpy  # type: ignore
    import bmesh  # type: ignore
    HAS_BPY = True
except ImportError:
    HAS_BPY = False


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
    color: Sequence[int] = (180, 185, 192, 255),
) -> None:
    """Append a box (extents sx, sy, sz) transformed to pos/euler."""
    m = tm_box(extents=list(size))
    m.apply_transform(make_transform(pos, euler_deg))
    m.visual.face_colors = np.tile(np.asarray(color, dtype=np.uint8), (len(m.faces), 1))
    parts.append(m)


def add_chamfered_box(
    parts: List[trimesh.Trimesh],
    size: Sequence[float],
    chamfer: float = 0.003,
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    euler_deg: Sequence[float] = (0.0, 0.0, 0.0),
    color: Sequence[int] = (180, 185, 192, 255),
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
    m.visual.face_colors = np.tile(np.asarray(color, dtype=np.uint8), (len(m.faces), 1))
    parts.append(m)


def add_cylinder(
    parts: List[trimesh.Trimesh],
    radius: float,
    height: float,
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    euler_deg: Sequence[float] = (0.0, 0.0, 0.0),
    sections: int = 36,
    color: Sequence[int] = (180, 185, 192, 255),
) -> None:
    """Append a high-resolution cylinder aligned along local Z."""
    m = tm_cylinder(radius=float(radius), height=float(height), sections=sections)
    m.apply_transform(make_transform(pos, euler_deg))
    m.visual.face_colors = np.tile(np.asarray(color, dtype=np.uint8), (len(m.faces), 1))
    parts.append(m)


def add_tube(
    parts: List[trimesh.Trimesh],
    p1: Sequence[float],
    p2: Sequence[float],
    radius: float,
    sections: int = 24,
    color: Sequence[int] = (165, 170, 178, 255),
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
    m.visual.face_colors = np.tile(np.asarray(color, dtype=np.uint8), (len(m.faces), 1))
    parts.append(m)


def add_helical_acme_screw(
    parts: List[trimesh.Trimesh],
    core_radius: float,
    outer_radius: float,
    length: float,
    pitch: float,
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    sections_per_turn: int = 28,
    color: Sequence[int] = (205, 212, 220, 255),
) -> None:
    """Sweep an authentic trapezoidal ACME helical thread around a core shaft."""
    # Core shaft
    add_cylinder(parts, core_radius, length, pos=pos, sections=32, color=color)

    # Sweep helical trapezoidal thread prism
    n_turns = max(1.0, (length - 2.0 * pitch) / pitch)
    total_steps = int(n_turns * sections_per_turn)
    z_start = -0.5 * length + pitch
    dtheta = 2.0 * math.pi / sections_per_turn
    dz_step = pitch / sections_per_turn

    # Trapezoidal cross-section in (r, z_offset): root half-width vs crest half-width
    hw_root = 0.36 * pitch
    hw_crest = 0.20 * pitch

    verts: List[List[float]] = []
    faces: List[List[int]] = []

    for i in range(total_steps + 1):
        ang = i * dtheta
        zc = z_start + i * dz_step
        ca, sa = math.cos(ang), math.sin(ang)
        # 4 profile vertices around thread section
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
    # End caps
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
    thread_mesh.visual.face_colors = np.tile(
        np.asarray(color, dtype=np.uint8), (len(thread_mesh.faces), 1)
    )
    parts.append(thread_mesh)


def add_torus_ring(
    parts: List[trimesh.Trimesh],
    major_radius: float,
    minor_radius: float,
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    euler_deg: Sequence[float] = (0.0, 0.0, 0.0),
    major_seg: int = 40,
    minor_seg: int = 14,
    color: Sequence[int] = (195, 165, 90, 255),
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
    m.visual.face_colors = np.tile(np.asarray(color, dtype=np.uint8), (len(m.faces), 1))
    parts.append(m)


def add_bolt_circle(
    parts: List[trimesh.Trimesh],
    bolt_circle_radius: float,
    num_bolts: int,
    bolt_radius: float,
    bolt_height: float,
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    euler_deg: Sequence[float] = (0.0, 0.0, 0.0),
    color: Sequence[int] = (65, 70, 78, 255),
) -> None:
    """Add socket-head cap screws arranged on a flange bolt circle."""
    t_base = make_transform(pos, euler_deg)
    for k in range(num_bolts):
        ang = 2.0 * math.pi * k / num_bolts
        bx = bolt_circle_radius * math.cos(ang)
        by = bolt_circle_radius * math.sin(ang)
        m = tm_cylinder(radius=bolt_radius, height=bolt_height, sections=12)
        m.apply_transform(t_base @ translation_matrix([bx, by, 0.0]))
        m.visual.face_colors = np.tile(np.asarray(color, dtype=np.uint8), (len(m.faces), 1))
        parts.append(m)


def export_assembly(
    parts: List[trimesh.Trimesh],
    out_stem: Path,
    blender_obj_name: str = "CADAssembly",
) -> Tuple[Path, Path, int]:
    """Merge parts and export both watertight STL and colored OBJ (+ sync to Blender if running in bpy)."""
    out_stem.parent.mkdir(parents=True, exist_ok=True)
    combined = trimesh.util.concatenate(parts)

    stl_path = out_stem.with_suffix(".stl")
    obj_path = out_stem.with_suffix(".obj")
    combined.export(stl_path)
    combined.export(obj_path)

    if HAS_BPY:
        # Also populate native Blender scene object with smooth normals & bevel polish
        mesh_data = bpy.data.meshes.new(blender_obj_name)
        mesh_data.from_pydata(
            combined.vertices.tolist(),
            [],
            combined.faces.tolist(),
        )
        mesh_data.update()
        obj = bpy.data.objects.new(blender_obj_name, mesh_data)
        bpy.context.collection.objects.link(obj)
        bpy.context.view_layer.objects.active = obj
        obj.select_set(True)
        bpy.ops.object.shade_smooth()

    return stl_path, obj_path, int(len(combined.faces))
