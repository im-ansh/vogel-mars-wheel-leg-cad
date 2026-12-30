"""Blender / Standalone CAD Generator for the 2-DOF Active Wheel-Leg Suspension.

Designs 6 articulated machinery sub-assemblies (for left/right mounting):
1. `leg_wishbone_arm`     : CNC-pocketed upper/lower titanium A-arms + Heim spherical joints + chassis clevis
2. `leg_hip_gimbal`       : Harmonic-drive hip pitch gearbox + 12-bolt flange + BLDC motor housing + dual linear barrel
3. `leg_acme_screw`       : Precision helical-threaded Ø16 mm ACME trapezoidal lead screw + flanged bronze nut
4. `leg_guide_carriage`   : Twin Ø12 mm chrome guide rails + LM12UU pillow-block bearings + slotted dust shroud
5. `leg_wheel_fork`       : Tapered dual-cheek U-fork wheel knuckle + cross-yoke bridge + planetary hub motor casing
6. `leg_grouser_wheel`    : 0.25 m Mars Perseverance/OSR titanium wheel with 18 chevron cleats & 6 curved spiral spokes
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Dict, List

import trimesh

from blender_scripts.cad_core import (
    add_bolt_circle,
    add_box,
    add_chamfered_box,
    add_cylinder,
    add_helical_acme_screw,
    add_torus_ring,
    add_tube,
    export_assembly,
)

# Color palette (RGBA uint8)
TI_ALLOY = (158, 164, 172, 255)
DARK_ANODIZED = (48, 56, 66, 255)
STEEL_CHROME = (212, 218, 226, 255)
BRONZE_NUT = (196, 148, 72, 255)
BOLT_DARK = (32, 36, 42, 255)
MARS_TIRE = (36, 39, 44, 255)
COPPER_SPOKE = (176, 118, 68, 255)


def build_wishbone_arm(out_dir: Path) -> int:
    """Inboard chassis clevis at y=0 spanning +0.18 m outward in +Y to hip gimbal."""
    parts: List[trimesh.Trimesh] = []
    # Chassis bolted mounting plate with 4 socket-head screws
    add_chamfered_box(parts, (0.16, 0.022, 0.12), chamfer=0.004, pos=(0.0, 0.0, 0.0), color=DARK_ANODIZED)
    add_bolt_circle(parts, 0.055, 4, 0.0045, 0.026, pos=(0.0, 0.0, 0.0), euler_deg=(90, 0, 0), color=BOLT_DARK)

    # Upper & lower machined clevis ears
    for z_ear in (0.042, -0.042):
        add_chamfered_box(parts, (0.05, 0.036, 0.024), chamfer=0.003, pos=(0.055, 0.018, z_ear), color=DARK_ANODIZED)
        add_chamfered_box(parts, (0.05, 0.036, 0.024), chamfer=0.003, pos=(-0.055, 0.018, z_ear), color=DARK_ANODIZED)

    # Triangulated Ti-6Al-4V wishbone struts -> outboard hip pivot (0, 0.18, 0)
    add_tube(parts, (0.055, 0.025, 0.042), (0.0, 0.165, 0.022), 0.012, color=TI_ALLOY)
    add_tube(parts, (-0.055, 0.025, 0.042), (0.0, 0.165, 0.022), 0.012, color=TI_ALLOY)
    add_tube(parts, (0.065, 0.025, -0.042), (0.0, 0.165, -0.022), 0.013, color=TI_ALLOY)
    add_tube(parts, (-0.065, 0.025, -0.042), (0.0, 0.165, -0.022), 0.013, color=TI_ALLOY)
    # Cross brace gusset
    add_tube(parts, (0.028, 0.095, 0.032), (-0.028, 0.095, -0.032), 0.008, color=TI_ALLOY)

    # Spherical Heim rod-end bearing housings at outboard pivot
    add_cylinder(parts, 0.024, 0.028, pos=(0.0, 0.165, 0.022), euler_deg=(90, 0, 0), color=DARK_ANODIZED)
    add_cylinder(parts, 0.024, 0.028, pos=(0.0, 0.165, -0.022), euler_deg=(90, 0, 0), color=DARK_ANODIZED)
    _, _, nf = export_assembly(parts, out_dir / "leg_wishbone_arm", "WishboneArm")
    return nf


def build_hip_gimbal(out_dir: Path) -> int:
    """Harmonic-drive hip pitch gimbal, motor drum, 12-bolt flange, and upper guide barrel."""
    parts: List[trimesh.Trimesh] = []
    # Main cross-roller bearing turret around Y axis
    add_cylinder(parts, 0.044, 0.072, pos=(0.0, 0.0, 0.0), euler_deg=(90, 0, 0), sections=40, color=DARK_ANODIZED)
    add_torus_ring(parts, 0.042, 0.005, pos=(0.0, 0.032, 0.0), euler_deg=(90, 0, 0), color=TI_ALLOY)
    add_bolt_circle(parts, 0.034, 10, 0.0032, 0.076, pos=(0.0, 0.0, 0.0), euler_deg=(90, 0, 0), color=BOLT_DARK)

    # Harmonic-drive BLDC servo actuator housing cantilevered aft (-X)
    add_cylinder(parts, 0.033, 0.088, pos=(-0.052, 0.0, 0.0), euler_deg=(0, 90, 0), sections=36, color=TI_ALLOY)
    add_cylinder(parts, 0.036, 0.018, pos=(-0.095, 0.0, 0.0), euler_deg=(0, 90, 0), sections=36, color=DARK_ANODIZED)
    # Cooling rings on motor housing
    for x_fin in (-0.040, -0.056, -0.072):
        add_torus_ring(parts, 0.034, 0.003, pos=(x_fin, 0.0, 0.0), euler_deg=(0, 90, 0), color=DARK_ANODIZED)

    # Vertical telescoping linear actuator barrel + top drive motor cap
    add_cylinder(parts, 0.032, 0.25, pos=(0.0, 0.0, 0.01), sections=40, color=TI_ALLOY)
    add_cylinder(parts, 0.038, 0.048, pos=(0.0, 0.0, 0.155), sections=36, color=DARK_ANODIZED)
    add_bolt_circle(parts, 0.030, 8, 0.003, 0.052, pos=(0.0, 0.0, 0.155), color=BOLT_DARK)
    # Twin linear bearing side guide sleeves (at x = +-0.028)
    for x_slv in (-0.028, 0.028):
        add_chamfered_box(parts, (0.026, 0.034, 0.17), chamfer=0.003, pos=(x_slv, 0.0, -0.025), color=DARK_ANODIZED)
        add_torus_ring(parts, 0.013, 0.003, pos=(x_slv, 0.0, -0.112), color=BRONZE_NUT)

    # Lower structural collar
    add_chamfered_box(parts, (0.092, 0.052, 0.024), chamfer=0.004, pos=(0.0, 0.0, -0.115), color=DARK_ANODIZED)
    _, _, nf = export_assembly(parts, out_dir / "leg_hip_gimbal", "HipGimbal")
    return nf


def build_acme_screw(out_dir: Path) -> int:
    """Precision helical ACME trapezoidal lead screw + flanged bronze nut."""
    parts: List[trimesh.Trimesh] = []
    # Helical lead screw spanning z in [-0.18, +0.16]
    add_helical_acme_screw(
        parts,
        core_radius=0.0085,
        outer_radius=0.0115,
        length=0.33,
        pitch=0.009,
        pos=(0.0, 0.0, -0.01),
        color=STEEL_CHROME,
    )
    # Flanged phosphor-bronze self-locking lead nut block
    add_cylinder(parts, 0.020, 0.028, pos=(0.0, 0.0, -0.065), sections=28, color=BRONZE_NUT)
    add_cylinder(parts, 0.028, 0.009, pos=(0.0, 0.0, -0.053), sections=28, color=BRONZE_NUT)
    add_bolt_circle(parts, 0.022, 4, 0.0025, 0.012, pos=(0.0, 0.0, -0.053), color=BOLT_DARK)
    _, _, nf = export_assembly(parts, out_dir / "leg_acme_screw", "AcmeLeadScrew")
    return nf


def build_guide_carriage(out_dir: Path) -> int:
    """Twin hardened linear rails + LM12UU pillow-block bearings + lower carriage bridge."""
    parts: List[trimesh.Trimesh] = []
    # Twin parallel hardened guide rails (stopped at yokes above wheel clearance)
    for x_r in (-0.028, 0.028):
        add_cylinder(parts, 0.008, 0.27, pos=(x_r, 0.0, 0.005), sections=24, color=STEEL_CHROME)
        # Pillow block bearing housing
        add_chamfered_box(parts, (0.028, 0.032, 0.030), chamfer=0.003, pos=(x_r, 0.0, -0.105), color=DARK_ANODIZED)
    # Central carriage bridge tying screw nut to twin rails cleanly above 0.125 m wheel top (-0.140 m)
    add_chamfered_box(parts, (0.088, 0.044, 0.022), chamfer=0.004, pos=(0.0, 0.0, -0.122), color=TI_ALLOY)
    add_bolt_circle(parts, 0.018, 4, 0.003, 0.026, pos=(0.0, 0.0, -0.122), color=BOLT_DARK)
    _, _, nf = export_assembly(parts, out_dir / "leg_guide_carriage", "GuideCarriage")
    return nf


def build_wheel_fork(out_dir: Path) -> int:
    """Dual-cheek CNC U-fork wheel knuckle straddling the 0.10 m wheel + hub motor cap."""
    parts: List[trimesh.Trimesh] = []
    # Top bridge yoke clearing 0.125 m wheel radius (-0.265 + 0.125 = -0.140 m -> yoke at -0.128 m)
    add_chamfered_box(parts, (0.078, 0.162, 0.020), chamfer=0.004, pos=(0.0, 0.0, -0.128), color=DARK_ANODIZED)
    # Tapered dual structural fork cheeks (y = +-0.072 m) down to axle (z = -0.265 m)
    for sy in (-1.0, 1.0):
        add_chamfered_box(parts, (0.058, 0.016, 0.145), chamfer=0.003, pos=(0.0, 0.072 * sy, -0.198), color=TI_ALLOY)
        # Rib stiffener + bearing boss at axle
        add_cylinder(parts, 0.032, 0.024, pos=(0.0, 0.074 * sy, -0.265), euler_deg=(90, 0, 0), sections=28, color=DARK_ANODIZED)
        add_bolt_circle(parts, 0.022, 6, 0.0025, 0.028, pos=(0.0, 0.074 * sy, -0.265), euler_deg=(90, 0, 0), color=BOLT_DARK)
    # Axle shaft
    add_cylinder(parts, 0.014, 0.164, pos=(0.0, 0.0, -0.265), euler_deg=(90, 0, 0), sections=24, color=STEEL_CHROME)
    _, _, nf = export_assembly(parts, out_dir / "leg_wheel_fork", "WheelFork")
    return nf


def build_grouser_wheel(out_dir: Path) -> int:
    """0.25 m diameter Mars wheel with curved titanium spokes & 18 chevron grousers."""
    parts: List[trimesh.Trimesh] = []
    # Main rim drum + inner recessed web + planetary hub motor housing
    add_cylinder(parts, 0.118, 0.100, pos=(0.0, 0.0, 0.0), euler_deg=(90, 0, 0), sections=48, color=MARS_TIRE)
    add_cylinder(parts, 0.104, 0.104, pos=(0.0, 0.0, 0.0), euler_deg=(90, 0, 0), sections=48, color=TI_ALLOY)
    add_cylinder(parts, 0.095, 0.108, pos=(0.0, 0.0, 0.0), euler_deg=(90, 0, 0), sections=48, color=MARS_TIRE)
    add_cylinder(parts, 0.042, 0.114, pos=(0.0, 0.0, 0.0), euler_deg=(90, 0, 0), sections=32, color=DARK_ANODIZED)
    add_bolt_circle(parts, 0.032, 8, 0.003, 0.118, pos=(0.0, 0.0, 0.0), euler_deg=(90, 0, 0), color=BOLT_DARK)

    # 6 spiral/curved spring spokes
    for k in range(6):
        ang = k * 60.0 + 15.0
        rad = math.radians(ang)
        cx = 0.068 * math.cos(rad)
        cz = 0.068 * math.sin(rad)
        add_chamfered_box(
            parts,
            (0.060, 0.088, 0.009),
            chamfer=0.002,
            pos=(cx, 0.0, cz),
            euler_deg=(0.0, -ang + 24.0, 0.0),
            color=COPPER_SPOKE,
        )

    # 18 chevron Mars grousers around r = 0.121 m -> effective outer radius 0.125 m
    for k in range(18):
        ang = k * 20.0
        rad = math.radians(ang)
        gx = 0.121 * math.cos(rad)
        gz = 0.121 * math.sin(rad)
        # Split V-chevron halves
        add_box(parts, (0.008, 0.044, 0.011), pos=(gx, 0.024, gz), euler_deg=(14.0, -ang, 0.0), color=TI_ALLOY)
        add_box(parts, (0.008, 0.044, 0.011), pos=(gx, -0.024, gz), euler_deg=(-14.0, -ang, 0.0), color=TI_ALLOY)

    _, _, nf = export_assembly(parts, out_dir / "leg_grouser_wheel", "GrouserWheel")
    return nf


def build_all_leg_parts(out_dir: Path) -> Dict[str, int]:
    return {
        "leg_wishbone_arm": build_wishbone_arm(out_dir),
        "leg_hip_gimbal": build_hip_gimbal(out_dir),
        "leg_acme_screw": build_acme_screw(out_dir),
        "leg_guide_carriage": build_guide_carriage(out_dir),
        "leg_wheel_fork": build_wheel_fork(out_dir),
        "leg_grouser_wheel": build_grouser_wheel(out_dir),
    }


if __name__ == "__main__":
    counts = build_all_leg_parts(Path(__file__).resolve().parents[1] / "meshes")
    print("Built articulated leg CAD meshes:", counts)
