"""Blender / Standalone CAD Generator for the STIM300 Gyroscope & MEMS IMU Module.

Designs two detailed aerospace hardware sub-assemblies:
1. `gyro_stim300_housing` : CNC-milled EMI-shielded aluminum enclosure with corner
   vibration-isolation mounting ears, M3 socket-head cap screws, top heatsink ribs,
   and Micro-D 15-pin D-sub telemetry connector shell.
2. `gyro_stim300_core`    : Precision 3-axis gimbaled gyroscope / MEMS proof-mass core
   (nested orthogonal aluminum/brass gimbal rings, spinning inertial rotor flywheel,
   ceramic sensor carrier PCB, and gold bond-pad array).
"""

from __future__ import annotations

from pathlib import Path
from typing import Dict, List

import trimesh

from blender_scripts.cad_core import (
    add_bolt_circle,
    add_box,
    add_chamfered_box,
    add_cylinder,
    add_torus_ring,
    export_assembly,
)

ALU_ANODIZED = (52, 62, 74, 255)
ALU_RAW = (192, 198, 206, 255)
BRASS_ROTOR = (212, 172, 74, 255)
GOLD_KAPTON = (224, 168, 46, 255)
PCB_GREEN = (28, 96, 62, 255)
BOLT_DARK = (32, 36, 42, 255)


def build_gyro_housing(out_dir: Path) -> int:
    """Build CNC-machined STIM300 tactical IMU enclosure (scaled showcase dimensions)."""
    parts: List[trimesh.Trimesh] = []
    # Main chamfered billet body (92 x 66 x 40 mm)
    add_chamfered_box(parts, (0.092, 0.066, 0.036), chamfer=0.004, pos=(0.0, 0.0, 0.018), color=ALU_ANODIZED)
    # Precision lid cover + 6 perimeter socket screws
    add_chamfered_box(parts, (0.088, 0.062, 0.006), chamfer=0.002, pos=(0.0, 0.0, 0.038), color=ALU_RAW)
    for sx in (-0.036, 0.0, 0.036):
        for sy in (-0.024, 0.024):
            add_cylinder(parts, 0.0024, 0.008, pos=(sx, sy, 0.041), sections=12, color=BOLT_DARK)

    # Top machined heatsink fins
    for i in range(-3, 4):
        add_box(parts, (0.056, 0.0022, 0.006), pos=(0.0, i * 0.0065, 0.043), color=ALU_RAW)

    # 4 corner mounting ears + vibration isolation grommets
    for sx in (-1, 1):
        for sy in (-1, 1):
            ex, ey = 0.052 * sx, 0.028 * sy
            add_chamfered_box(parts, (0.018, 0.018, 0.008), chamfer=0.002, pos=(ex, ey, 0.004), color=ALU_RAW)
            add_torus_ring(parts, 0.0055, 0.0022, pos=(ex, ey, 0.008), color=BOLT_DARK)
            add_cylinder(parts, 0.0028, 0.012, pos=(ex, ey, 0.006), sections=12, color=BOLT_DARK)

    # Micro-D 15-pin aerospace connector shroud on -X bulkhead + jackscrews
    add_chamfered_box(parts, (0.014, 0.036, 0.014), chamfer=0.002, pos=(-0.052, 0.0, 0.018), color=GOLD_KAPTON)
    add_box(parts, (0.016, 0.028, 0.009), pos=(-0.054, 0.0, 0.018), color=BOLT_DARK)
    add_cylinder(parts, 0.0022, 0.018, pos=(-0.054, 0.015, 0.018), euler_deg=(0, 90, 0), color=ALU_RAW)
    add_cylinder(parts, 0.0022, 0.018, pos=(-0.054, -0.015, 0.018), euler_deg=(0, 90, 0), color=ALU_RAW)

    _, _, nf = export_assembly(parts, out_dir / "gyro_stim300_housing", "Stim300Housing")
    return nf


def build_gyro_core(out_dir: Path) -> int:
    """Build detailed internal 3-axis gyroscope gimbal ring & MEMS proof-mass core."""
    parts: List[trimesh.Trimesh] = []
    # Base ceramic carrier PCB + gold wirebond pads
    add_chamfered_box(parts, (0.072, 0.052, 0.005), chamfer=0.002, pos=(0.0, 0.0, 0.004), color=PCB_GREEN)
    for px in (-0.028, -0.014, 0.0, 0.014, 0.028):
        add_box(parts, (0.006, 0.004, 0.002), pos=(px, -0.022, 0.007), color=GOLD_KAPTON)

    # Outer & inner gimbal frames + spinning brass inertial flywheel rotor
    add_cylinder(parts, 0.004, 0.044, pos=(0.0, 0.0, 0.028), color=ALU_RAW)
    add_torus_ring(parts, 0.024, 0.0032, pos=(0.0, 0.0, 0.032), euler_deg=(90, 0, 0), color=ALU_ANODIZED)
    add_torus_ring(parts, 0.018, 0.0028, pos=(0.0, 0.0, 0.032), euler_deg=(0, 90, 0), color=ALU_RAW)
    add_cylinder(parts, 0.013, 0.009, pos=(0.0, 0.0, 0.032), sections=32, color=BRASS_ROTOR)
    add_bolt_circle(parts, 0.009, 6, 0.0014, 0.010, pos=(0.0, 0.0, 0.032), color=BOLT_DARK)

    # 3 orthogonal MEMS sensing chips mounted on PCB pedestal
    add_chamfered_box(parts, (0.012, 0.012, 0.006), chamfer=0.001, pos=(0.024, 0.012, 0.009), color=BOLT_DARK)
    add_chamfered_box(parts, (0.010, 0.010, 0.009), chamfer=0.001, pos=(-0.024, 0.012, 0.011), color=GOLD_KAPTON)

    _, _, nf = export_assembly(parts, out_dir / "gyro_stim300_core", "Stim300GyroCore")
    return nf


def build_all_gyro_parts(out_dir: Path) -> Dict[str, int]:
    return {
        "gyro_stim300_housing": build_gyro_housing(out_dir),
        "gyro_stim300_core": build_gyro_core(out_dir),
    }


if __name__ == "__main__":
    counts = build_all_gyro_parts(Path(__file__).resolve().parents[1] / "meshes")
    print("Built STIM300 gyroscope CAD meshes:", counts)
