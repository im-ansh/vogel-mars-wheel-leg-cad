"""Blender / Standalone CAD Generator for the STIM300 Gyroscope & MEMS IMU Module.

Designs two intricate aerospace inertial hardware sub-assemblies:
1. `gyro_stim300_housing` : CNC EMI-shielded billet enclosure, stepped lid w/ 9 skived fins,
   vibration-isolation Sorbothane ears w/ M3 socket bolts, barometric purge vent,
   underside Kapton survival heater patch, and 15-pin Micro-D shell w/ discrete gold pins.
2. `gyro_stim300_core`    : 6-layer polyimide IMU PCBA w/ QFP DSP package, SMD inductors &
   capacitors, 3 orthogonal MEMS sensor dies, RF shield frame, and precision 3-axis
   gimbaled proof-mass rotor w/ brass flywheel, jewel pivot screws & optical pickoffs.
"""

from __future__ import annotations

from pathlib import Path
from typing import Dict, List, Tuple

import trimesh

from blender_scripts.cad_core import (
    add_bolt_circle,
    add_box,
    add_chamfered_box,
    add_connector_pins,
    add_cylinder,
    add_hex_nut,
    add_hollow_ring,
    add_ic_package,
    add_socket_bolt,
    add_torus_ring,
    export_assembly,
)


def _record(stats, subparts_map, name: str, result) -> None:
    _, _, nf, sp = result
    stats[name] = nf
    subparts_map[name] = sp


def build_gyro_housing(out_dir: Path):
    """Build CNC-machined STIM300 tactical IMU enclosure w/ 15-pin Micro-D & Kapton heater."""
    parts: List[trimesh.Trimesh] = []

    # Main chamfered anodized billet chassis (94 x 68 x 36 mm) + O-ring perimeter seal groove
    add_chamfered_box(parts, (0.094, 0.068, 0.034), chamfer=0.004, pos=(0.0, 0.0, 0.017), mat_name="anodized")
    add_chamfered_box(parts, (0.096, 0.070, 0.002), chamfer=0.001, pos=(0.0, 0.0, 0.034), mat_name="silicon_ic")

    # Stepped bolted lid + 8 ISO M3 socket fasteners
    add_chamfered_box(parts, (0.090, 0.064, 0.006), chamfer=0.002, pos=(0.0, 0.0, 0.038), mat_name="titanium")
    for sx in (-0.038, -0.012, 0.012, 0.038):
        for sy in (-0.025, 0.025):
            add_socket_bolt(parts, 0.0022, 0.0035, pos=(sx, sy, 0.042))

    # 9 machined cross-flow micro-heatsink fins across top lid
    for i in range(-4, 5):
        add_box(parts, (0.056, 0.002, 0.0065), pos=(0.0, i * 0.0052, 0.044), mat_name="titanium")

    # Side datum alignment fiducial pins & barometric purge vent valve (+X bulkhead)
    add_cylinder(parts, 0.0055, 0.008, pos=(0.049, 0.0, 0.020), euler_deg=(0, 90, 0), sections=16, mat_name="bronze")
    add_hex_nut(parts, 0.007, 0.004, pos=(0.051, 0.0, 0.020), euler_deg=(0, 90, 0), mat_name="bronze")
    add_cylinder(parts, 0.0025, 0.006, pos=(0.048, -0.020, 0.012), euler_deg=(0, 90, 0), sections=12, mat_name="chrome")

    # Underside / side Kapton thin-film survival heater foil & RTD sensor pad
    add_box(parts, (0.064, 0.002, 0.022), pos=(0.0, 0.035, 0.018), mat_name="gold_kapton")
    add_box(parts, (0.012, 0.003, 0.010), pos=(0.022, 0.036, 0.018), mat_name="copper")

    # 4 corner mounting ears + Sorbothane vibration-isolation bushings + M3 socket screws
    for sx in (-1, 1):
        for sy in (-1, 1):
            ex, ey = 0.054 * sx, 0.028 * sy
            add_chamfered_box(parts, (0.018, 0.018, 0.008), chamfer=0.002, pos=(ex, ey, 0.004), mat_name="titanium")
            add_torus_ring(parts, 0.0058, 0.0022, pos=(ex, ey, 0.009), mat_name="silicon_ic")
            add_socket_bolt(parts, 0.0028, 0.0045, pos=(ex, ey, 0.012))

    # Micro-D 15-pin aerospace telemetry connector on -X bulkhead w/ pins centered cleanly inside cavity
    add_chamfered_box(parts, (0.014, 0.038, 0.015), chamfer=0.002, pos=(-0.052, 0.0, 0.018), mat_name="gold_kapton")
    add_box(parts, (0.008, 0.030, 0.010), pos=(-0.057, 0.0, 0.018), mat_name="silicon_ic")
    add_connector_pins(parts, 7, 2, 0.0036, 0.0036, 0.0008, 0.006, pos=(-0.059, 0.0, 0.018), euler_deg=(0, 90, 0))
    # Retaining captive jackscrews
    for sy_j in (-0.016, 0.016):
        add_cylinder(parts, 0.0022, 0.018, pos=(-0.054, sy_j, 0.018), euler_deg=(0, 90, 0), sections=12, mat_name="chrome")

    return export_assembly(parts, out_dir / "gyro_stim300_housing", "Stim300Housing")


def build_gyro_core(out_dir: Path):
    """Build detailed internal 3-axis gyroscope gimbal ring, MEMS triad & SMD ceramic PCBA."""
    parts: List[trimesh.Trimesh] = []

    # Multi-layer polyimide carrier PCBA + gold wirebond edge array & RF shield fence
    add_chamfered_box(parts, (0.076, 0.056, 0.0045), chamfer=0.002, pos=(0.0, 0.0, 0.003), mat_name="pcb_emerald")
    for px in (-0.030, -0.020, -0.010, 0.0, 0.010, 0.020, 0.030):
        add_box(parts, (0.0045, 0.0045, 0.0018), pos=(px, -0.025, 0.006), mat_name="gold_kapton")
        add_box(parts, (0.0045, 0.0045, 0.0018), pos=(px, 0.025, 0.006), mat_name="gold_kapton")

    # Gold RF shielding fence around digital/analog mixed-signal region
    add_hollow_ring(parts, 0.009, 0.0105, 0.008, pos=(-0.026, -0.014, 0.009), sections=4, mat_name="gold_kapton")

    # Main QFP DSP / Sensor-Fusion IC package w/ gull-wing leads + power chokes & caps
    add_ic_package(parts, (0.014, 0.014, 0.0035), pos=(0.026, -0.013, 0.0075), pins_per_side=7)
    add_torus_ring(parts, 0.0045, 0.0016, pos=(0.026, 0.016, 0.008), mat_name="copper")
    for cy_c in (0.012, 0.019):
        add_box(parts, (0.005, 0.003, 0.003), pos=(0.014, cy_c, 0.007), mat_name="bronze")

    # Orthogonal 3-Axis MEMS Triad (X/Y/Z accelerometer & gyro packages on ceramic riser)
    add_chamfered_box(parts, (0.016, 0.016, 0.008), chamfer=0.001, pos=(-0.025, 0.014, 0.009), mat_name="ceramic_white")
    add_ic_package(parts, (0.009, 0.009, 0.003), pos=(-0.025, 0.014, 0.014), pins_per_side=5)
    add_ic_package(parts, (0.007, 0.007, 0.003), pos=(-0.025, 0.006, 0.009), euler_deg=(90, 0, 0), pins_per_side=4)

    # Central Pedestal + Precision 3-Axis Gimbaled Inertial Rotor Assembly
    add_cylinder(parts, 0.008, 0.006, pos=(0.0, 0.0, 0.008), sections=24, mat_name="anodized")
    # Vertical Yoke Stanchions + Jewel Pivot Screws
    for sy_y in (-0.027, 0.027):
        add_box(parts, (0.005, 0.004, 0.032), pos=(0.0, sy_y, 0.022), mat_name="titanium")
        add_hex_nut(parts, 0.0038, 0.003, pos=(0.0, sy_y * 1.08, 0.033), euler_deg=(90, 0, 0), mat_name="bronze")

    # Concentric Outer & Inner Gimbal Rings + Spinning Brass Flywheel + 6 balance screws
    add_torus_ring(parts, 0.025, 0.0032, pos=(0.0, 0.0, 0.033), euler_deg=(90, 0, 0), mat_name="anodized")
    add_torus_ring(parts, 0.019, 0.0028, pos=(0.0, 0.0, 0.033), euler_deg=(0, 90, 0), mat_name="chrome")
    add_cylinder(parts, 0.0022, 0.046, pos=(0.0, 0.0, 0.033), sections=16, mat_name="chrome")
    add_cylinder(parts, 0.014, 0.0085, pos=(0.0, 0.0, 0.033), sections=36, mat_name="bronze")
    add_bolt_circle(parts, 0.0095, 6, 0.0014, 0.010, pos=(0.0, 0.0, 0.033), mat_name="bolt_dark")

    # Dual Optical Differential Pickoff Photodiode Bridges
    for sx_p in (-0.018, 0.018):
        add_box(parts, (0.004, 0.006, 0.006), pos=(sx_p, 0.0, 0.014), mat_name="gold_kapton")

    return export_assembly(parts, out_dir / "gyro_stim300_core", "Stim300GyroCore")


def build_all_gyro_parts(out_dir: Path) -> Tuple[Dict[str, int], Dict[str, Dict[str, str]]]:
    stats: Dict[str, int] = {}
    subparts: Dict[str, Dict[str, str]] = {}
    _record(stats, subparts, "gyro_stim300_housing", build_gyro_housing(out_dir))
    _record(stats, subparts, "gyro_stim300_core", build_gyro_core(out_dir))
    return stats, subparts


if __name__ == "__main__":
    counts, _ = build_all_gyro_parts(Path(__file__).resolve().parents[1] / "meshes")
    print("Built STIM300 gyroscope CAD meshes:", counts)
