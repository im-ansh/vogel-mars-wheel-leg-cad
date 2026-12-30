"""Blender / Standalone CAD Generator for the LQR/ADRC Active Stabilizing Controller Module.

Designs a space-rated Warm-Electronics-Box power & stabilization controller (`stabilizer_controller_box`):
- Deep-finned CNC 7075-T6 aluminum radiator chassis (220 x 150 x 64 mm)
- 4x MIL-DTL-38999 circular bayonet harness connectors (for FL/FR/RL/RR dry screw legs)
- 1x STIM300 shielded IMU telemetry port + CAN/SpaceWire bulkhead connector
- Copper thermal busbar bridge & elastomer corner shock-isolation mounts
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

BOX_ANODIZED = (42, 48, 56, 255)
RAD_ALUMINUM = (188, 194, 202, 255)
COPPER_BUS = (186, 112, 62, 255)
GOLD_PIN = (224, 174, 52, 255)
BOLT_DARK = (26, 28, 34, 255)


def build_stabilizer_controller_box(out_dir: Path) -> int:
    """Build detailed aerospace active-suspension control & power driver module."""
    parts: List[trimesh.Trimesh] = []

    # Main CNC billet enclosure (220 x 150 x 56 mm)
    add_chamfered_box(parts, (0.220, 0.150, 0.056), chamfer=0.006, pos=(0.0, 0.0, 0.028), color=BOX_ANODIZED)
    # Bolted perimeter top plate
    add_chamfered_box(parts, (0.212, 0.142, 0.007), chamfer=0.003, pos=(0.0, 0.0, 0.058), color=RAD_ALUMINUM)
    for sx in (-0.095, -0.032, 0.032, 0.095):
        for sy in (-0.062, 0.062):
            add_cylinder(parts, 0.0028, 0.008, pos=(sx, sy, 0.062), sections=12, color=BOLT_DARK)

    # 11 Precision Cooling Heatsink Fins across top plate
    for i in range(-5, 6):
        add_box(parts, (0.165, 0.0032, 0.012), pos=(0.0, i * 0.010, 0.067), color=RAD_ALUMINUM)

    # Copper power-stage thermal busbar on +Y side
    add_chamfered_box(parts, (0.175, 0.010, 0.022), chamfer=0.002, pos=(0.0, 0.078, 0.028), color=COPPER_BUS)

    # 4x MIL-DTL-38999 Circular Bayonet Leg Motor/Encoder Connectors on +X bulkhead
    for idx, y_off in enumerate((-0.048, -0.016, 0.016, 0.048)):
        add_cylinder(parts, 0.013, 0.022, pos=(0.118, y_off, 0.030), euler_deg=(0, 90, 0), sections=24, color=RAD_ALUMINUM)
        add_torus_ring(parts, 0.0135, 0.0022, pos=(0.122, y_off, 0.030), euler_deg=(0, 90, 0), color=BOLT_DARK)
        add_cylinder(parts, 0.009, 0.024, pos=(0.119, y_off, 0.030), euler_deg=(0, 90, 0), sections=16, color=GOLD_PIN)

    # Shielded IMU + SpaceWire telemetry port on -X bulkhead
    add_cylinder(parts, 0.015, 0.022, pos=(-0.118, -0.028, 0.030), euler_deg=(0, 90, 0), sections=24, color=GOLD_PIN)
    add_chamfered_box(parts, (0.016, 0.036, 0.016), chamfer=0.002, pos=(-0.116, 0.028, 0.030), color=RAD_ALUMINUM)

    # 4x Corner Elastomer Vibration-Isolation Mounting Feet
    for sx in (-1, 1):
        for sy in (-1, 1):
            fx, fy = 0.102 * sx, 0.082 * sy
            add_chamfered_box(parts, (0.026, 0.022, 0.010), chamfer=0.003, pos=(fx, fy, 0.005), color=RAD_ALUMINUM)
            add_torus_ring(parts, 0.0065, 0.0025, pos=(fx, fy, 0.010), color=BOLT_DARK)
            add_cylinder(parts, 0.0035, 0.014, pos=(fx, fy, 0.008), sections=12, color=BOLT_DARK)

    _, _, nf = export_assembly(parts, out_dir / "stabilizer_controller_box", "StabilizerControllerBox")
    return nf


def build_all_stabilizer_parts(out_dir: Path) -> Dict[str, int]:
    return {"stabilizer_controller_box": build_stabilizer_controller_box(out_dir)}


if __name__ == "__main__":
    counts = build_all_stabilizer_parts(Path(__file__).resolve().parents[1] / "meshes")
    print("Built stabilizer controller CAD mesh:", counts)
