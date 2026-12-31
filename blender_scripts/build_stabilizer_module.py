"""Blender / Standalone CAD Generator for the LQR/ADRC Active Stabilizing Controller Module.

Designs two detailed aerospace avionics sub-assemblies:
1. `stabilizer_controller_box` : CNC 7075-T6 deep-finned radiator housing (220x150x64 mm) w/
   4x pinned MIL-DTL-38999 circular bayonet leg-harness ports, SpaceWire/CAN-FD bulkheads,
   STIM300 IMU port, diagnostic LED status bezel, copper thermal busbar & ground lug.
2. `stabilizer_internal_pcba`  : Exposed internal LQR/ADRC flight-computer & 4-channel BLDC
   MOSFET H-bridge power-driver PCBA w/ DSP/MCU IC, 4x toroidal copper chokes, 8x TO-263 FETs
   on a copper heat-spreader rail, DC-link bulk capacitors, shunt resistors & right-angle pins.
"""

from __future__ import annotations

from pathlib import Path
from typing import Dict, List, Tuple

import trimesh

from blender_scripts.cad_core import (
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


def build_stabilizer_controller_box(out_dir: Path):
    """Build detailed aerospace active-suspension control & power driver module."""
    parts: List[trimesh.Trimesh] = []

    # Main CNC 7075-T6 anodized enclosure tub (220 x 150 x 54 mm) + EMI seal gasket
    add_chamfered_box(parts, (0.220, 0.150, 0.054), chamfer=0.006, pos=(0.0, 0.0, 0.027), mat_name="anodized")
    add_chamfered_box(parts, (0.222, 0.152, 0.0025), chamfer=0.002, pos=(0.0, 0.0, 0.0545), mat_name="silicon_ic")

    # Bolted perimeter radiator top lid + 10 M4 socket cap screws
    add_chamfered_box(parts, (0.214, 0.144, 0.007), chamfer=0.003, pos=(0.0, 0.0, 0.059), mat_name="titanium")
    for sx in (-0.096, -0.048, 0.0, 0.048, 0.096):
        for sy in (-0.062, 0.062):
            add_socket_bolt(parts, 0.0026, 0.004, pos=(sx, sy, 0.064))

    # 13 Precision Cross-Cut Cooling Heatsink Fins across top plate
    for i in range(-6, 7):
        add_box(parts, (0.168, 0.0028, 0.013), pos=(0.0, i * 0.0086, 0.068), mat_name="titanium")

    # Top OLED / telemetry status diagnostic window bezel + status pins
    add_chamfered_box(parts, (0.042, 0.024, 0.005), chamfer=0.001, pos=(-0.068, 0.0, 0.064), mat_name="anodized")
    add_box(parts, (0.034, 0.016, 0.003), pos=(-0.068, 0.0, 0.066), mat_name="pcb_emerald")

    # High-current Copper power-stage thermal busbar + braided copper ground lug on +Y side
    add_chamfered_box(parts, (0.180, 0.011, 0.022), chamfer=0.002, pos=(0.0, 0.079, 0.028), mat_name="copper")
    for sx_b in (-0.070, 0.0, 0.070):
        add_socket_bolt(parts, 0.0026, 0.004, pos=(sx_b, 0.086, 0.028), euler_deg=(90, 0, 0))
    add_hex_nut(parts, 0.008, 0.006, pos=(-0.092, 0.079, 0.028), euler_deg=(90, 0, 0), mat_name="gold_kapton")

    # 4x MIL-DTL-38999 Circular Bayonet Leg Motor/Encoder Connectors (+X bulkhead) w/ recessed pin arrays
    for y_off in (-0.048, -0.016, 0.016, 0.048):
        add_cylinder(parts, 0.0135, 0.022, pos=(0.118, y_off, 0.030), euler_deg=(0, 90, 0), sections=28, mat_name="titanium")
        add_torus_ring(parts, 0.014, 0.0024, pos=(0.122, y_off, 0.030), euler_deg=(0, 90, 0), mat_name="anodized")
        add_cylinder(parts, 0.0095, 0.006, pos=(0.128, y_off, 0.030), euler_deg=(0, 90, 0), sections=20, mat_name="silicon_ic")
        add_connector_pins(parts, 3, 3, 0.0042, 0.0042, 0.0009, 0.008, pos=(0.132, y_off, 0.030), euler_deg=(0, 90, 0))

    # Shielded STIM300 IMU port + 9-pin SpaceWire / CAN-FD redundant bulkheads (-X wall)
    add_cylinder(parts, 0.0155, 0.022, pos=(-0.118, -0.030, 0.030), euler_deg=(0, 90, 0), sections=28, mat_name="gold_kapton")
    add_cylinder(parts, 0.011, 0.006, pos=(-0.128, -0.030, 0.030), euler_deg=(0, 90, 0), sections=20, mat_name="silicon_ic")
    add_connector_pins(parts, 3, 3, 0.0045, 0.0045, 0.001, 0.008, pos=(-0.132, -0.030, 0.030), euler_deg=(0, 90, 0))

    add_chamfered_box(parts, (0.016, 0.042, 0.018), chamfer=0.002, pos=(-0.116, 0.028, 0.030), mat_name="titanium")
    add_box(parts, (0.008, 0.034, 0.011), pos=(-0.123, 0.028, 0.030), mat_name="silicon_ic")
    add_connector_pins(parts, 2, 5, 0.005, 0.0035, 0.0009, 0.007, pos=(-0.127, 0.028, 0.030), euler_deg=(0, 90, 90))

    # 4x Corner Elastomer Vibration-Isolation Mounting Feet w/ stepped bushings & M4 socket bolts
    for sx in (-1, 1):
        for sy in (-1, 1):
            fx, fy = 0.104 * sx, 0.082 * sy
            add_chamfered_box(parts, (0.028, 0.022, 0.010), chamfer=0.003, pos=(fx, fy, 0.005), mat_name="titanium")
            add_torus_ring(parts, 0.0068, 0.0025, pos=(fx, fy, 0.011), mat_name="silicon_ic")
            add_socket_bolt(parts, 0.0032, 0.005, pos=(fx, fy, 0.014))

    return export_assembly(parts, out_dir / "stabilizer_controller_box", "StabilizerControllerBox")


def build_stabilizer_internal_pcba(out_dir: Path):
    """Build removable internal LQR/ADRC compute & 4-channel H-bridge motor driver PCBA."""
    parts: List[trimesh.Trimesh] = []

    # High-Tg Polyimide Mainboard (194 x 126 x 2.5 mm) on 4 brass hex standoffs
    add_chamfered_box(parts, (0.194, 0.126, 0.003), chamfer=0.002, pos=(0.0, 0.0, 0.008), mat_name="pcb_emerald")
    for sx in (-0.088, 0.088):
        for sy in (-0.054, 0.054):
            add_hex_nut(parts, 0.0045, 0.008, pos=(sx, sy, 0.003), mat_name="bronze")

    # Central LQR/ADRC Dual-Core Rad-Hard MCU / FPGA DSP Package + Quartz Clock + CAN/SpaceWire Transceivers
    add_ic_package(parts, (0.026, 0.026, 0.004), pos=(-0.036, 0.0, 0.012), pins_per_side=12)
    add_ic_package(parts, (0.014, 0.010, 0.003), pos=(-0.068, -0.024, 0.011), pins_per_side=6)
    add_ic_package(parts, (0.014, 0.010, 0.003), pos=(-0.068, 0.024, 0.011), pins_per_side=6)
    add_box(parts, (0.010, 0.006, 0.003), pos=(-0.036, 0.024, 0.011), mat_name="chrome")

    # Heavy Copper Thermal Spreader Rail + 8x TO-263 Power MOSFET Switches (4 H-bridge channels)
    add_chamfered_box(parts, (0.016, 0.112, 0.014), chamfer=0.002, pos=(0.022, 0.0, 0.016), mat_name="copper")
    for ch, y_ch in enumerate((-0.044, -0.015, 0.015, 0.044)):
        # Gate driver IC + pair of MOSFETs clamped to thermal rail
        add_ic_package(parts, (0.010, 0.012, 0.003), pos=(0.002, y_ch, 0.011), pins_per_side=5)
        add_box(parts, (0.008, 0.010, 0.006), pos=(0.015, y_ch - 0.006, 0.013), mat_name="silicon_ic")
        add_box(parts, (0.008, 0.010, 0.006), pos=(0.015, y_ch + 0.006, 0.013), mat_name="silicon_ic")
        # Toroidal copper buck/filter choke + DC-link bulk capacitor + current-sense shunt per channel
        add_torus_ring(parts, 0.009, 0.0038, pos=(0.048, y_ch, 0.016), mat_name="copper")
        add_cylinder(parts, 0.0065, 0.018, pos=(0.072, y_ch, 0.019), sections=20, mat_name="anodized")
        add_box(parts, (0.008, 0.004, 0.003), pos=(0.060, y_ch, 0.011), mat_name="bronze")

    # Right-angle Shrouded Connector Header Blocks + Gold Pin Contacts on +X and -X board edges
    add_chamfered_box(parts, (0.010, 0.102, 0.009), chamfer=0.0015, pos=(0.090, 0.0, 0.014), mat_name="silicon_ic")
    add_connector_pins(parts, 4, 2, 0.005, 0.028, 0.001, 0.010, pos=(0.096, 0.0, 0.014), euler_deg=(0, 90, 0))

    add_chamfered_box(parts, (0.010, 0.034, 0.009), chamfer=0.0015, pos=(-0.090, 0.0, 0.014), mat_name="silicon_ic")
    add_connector_pins(parts, 2, 5, 0.005, 0.004, 0.001, 0.009, pos=(-0.095, 0.0, 0.014), euler_deg=(0, 90, 0))

    return export_assembly(parts, out_dir / "stabilizer_internal_pcba", "StabilizerInternalPCBA")


def build_all_stabilizer_parts(out_dir: Path) -> Tuple[Dict[str, int], Dict[str, Dict[str, str]]]:
    stats: Dict[str, int] = {}
    subparts: Dict[str, Dict[str, str]] = {}
    _record(stats, subparts, "stabilizer_controller_box", build_stabilizer_controller_box(out_dir))
    _record(stats, subparts, "stabilizer_internal_pcba", build_stabilizer_internal_pcba(out_dir))
    return stats, subparts


if __name__ == "__main__":
    counts, _ = build_all_stabilizer_parts(Path(__file__).resolve().parents[1] / "meshes")
    print("Built stabilizer controller CAD meshes:", counts)
