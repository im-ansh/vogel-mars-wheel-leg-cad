"""Blender / Standalone CAD Generator for the 2-DOF Active Wheel-Leg Suspension.

Designs 7 highly detailed articulated machinery & harness sub-assemblies:
1. `leg_wishbone_arm`    : CNC-pocketed bulkhead, double-shear clevis + hex jam nuts, Ti-6Al-4V wishbones,
                           Heim spherical joints, load-cell PCB breakout & P-clamped flex harness
2. `leg_hip_gimbal`      : Exposed 14-ball cross-roller angular bearing, cutaway harmonic flexspline &
                           circular spline gear rings, 12 copper BLDC coils, optical encoder disc, Hall
                           stroke limit switches, magnetic linear scale & thrust bearing barrel
3. `leg_acme_screw`      : Smooth Tr16x4 helical ACME lead screw, angular-contact thrust bearing, keyed
                           anti-rotation collar, SAE-660 phosphor-bronze flanged nut & travel bumper
4. `leg_guide_carriage`  : Ground Ø16 mm chrome linear shafts, LM12UU pillow blocks w/ wiper seals,
                           CNC H-bridge carriage, magnetic readhead sensor PCB & umbilical clamp
5. `leg_wheel_fork`      : Truss-ribbed CNC U-fork, in-wheel cutaway planetary gearhead (sun + 3 planets
                           + internal ring gear + copper stator), torque-sensor collar & fork flex conduit
6. `leg_grouser_wheel`   : Multi-ring Mars wheel, 6 spiral Ti flexure spokes, dual 12-bolt beadlock rings,
                           18 chevron cleats w/ 36 titanium rivets & sealed planetary Braycote end-cap
7. `leg_cable_harness`   : Dynamic 3D braided umbilical cable harnesses w/ Kapton strain boots, P-clamps,
                           and MIL-DTL-38999 circular motor bulkhead plug w/ recessed gold pins
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Dict, List, Tuple

import trimesh

from blender_scripts.cad_core import (
    add_bearing_assembly,
    add_bolt_circle,
    add_box,
    add_chamfered_box,
    add_connector_pins,
    add_cylinder,
    add_helical_acme_screw,
    add_hex_nut,
    add_hollow_ring,
    add_ic_package,
    add_internal_ring_gear,
    add_socket_bolt,
    add_spline_cable,
    add_spur_gear,
    add_torus_ring,
    add_tube,
    export_assembly,
)


def _record(stats, subparts_map, name: str, result) -> None:
    _, _, nf, sp = result
    stats[name] = nf
    subparts_map[name] = sp


def build_wishbone_arm(out_dir: Path):
    """Inboard CNC chassis bulkhead + double-shear Ti wishbone A-arms + load-cell breakout."""
    parts: List[trimesh.Trimesh] = []

    # Stepped CNC pocketed mounting plate (recessed central pocket + perimeter rim ribs)
    add_chamfered_box(parts, (0.168, 0.014, 0.128), chamfer=0.004, pos=(0.0, 0.002, 0.0), mat_name="anodized")
    # Raised perimeter flange rails forming CNC pocket
    add_chamfered_box(parts, (0.166, 0.010, 0.018), chamfer=0.002, pos=(0.0, 0.010, 0.055), mat_name="titanium")
    add_chamfered_box(parts, (0.166, 0.010, 0.018), chamfer=0.002, pos=(0.0, 0.010, -0.055), mat_name="titanium")
    add_chamfered_box(parts, (0.020, 0.010, 0.118), chamfer=0.002, pos=(0.074, 0.010, 0.0), mat_name="titanium")
    add_chamfered_box(parts, (0.020, 0.010, 0.118), chamfer=0.002, pos=(-0.074, 0.010, 0.0), mat_name="titanium")

    # 6x ISO 4762 socket bolts w/ stainless washers on bulkhead perimeter
    for bx in (-0.072, 0.0, 0.072):
        for bz in (-0.055, 0.055):
            add_socket_bolt(parts, 0.0045, 0.006, pos=(bx, 0.016, bz), euler_deg=(-90, 0, 0))
    # 2x Precision steel alignment dowel pins (protruding outboard inside CNC pocket, flush on chassis face)
    for bx in (-0.036, 0.036):
        add_cylinder(parts, 0.0032, 0.012, pos=(bx, 0.009, 0.0), euler_deg=(90, 0, 0), sections=16, mat_name="chrome")
    # Recessed chassis interface seal groove pad on -Y face
    add_chamfered_box(parts, (0.140, 0.003, 0.100), chamfer=0.001, pos=(0.0, -0.0055, 0.0), mat_name="titanium")

    # Upper & lower machined double-shear clevis ears + cross pivot bolts + hex jam nuts
    for z_ear in (0.042, -0.042):
        for x_ear in (0.055, -0.055):
            add_chamfered_box(parts, (0.044, 0.038, 0.022), chamfer=0.003, pos=(x_ear, 0.024, z_ear), mat_name="anodized")
            add_cylinder(parts, 0.006, 0.032, pos=(x_ear, 0.028, z_ear), sections=16, mat_name="chrome")
            add_hex_nut(parts, 0.009, 0.005, pos=(x_ear, 0.028, z_ear + 0.014), mat_name="chrome")

    # Strain-gauge amplifier breakout box mounted inside center CNC pocket
    add_chamfered_box(parts, (0.054, 0.010, 0.036), chamfer=0.002, pos=(0.0, 0.012, 0.0), mat_name="pcb_emerald")
    add_ic_package(parts, (0.016, 0.005, 0.014), pos=(-0.010, 0.019, 0.0), euler_deg=(90, 0, 0), pins_per_side=5)
    add_box(parts, (0.012, 0.008, 0.020), pos=(0.016, 0.017, 0.0), mat_name="gold_kapton")

    # Triangulated Ti-6Al-4V wishbone struts -> outboard hip pivot (0, 0.165, ±0.022)
    struts = [
        ((0.055, 0.028, 0.042), (0.0, 0.165, 0.022), 0.0115),
        ((-0.055, 0.028, 0.042), (0.0, 0.165, 0.022), 0.0115),
        ((0.062, 0.028, -0.042), (0.0, 0.165, -0.022), 0.0125),
        ((-0.062, 0.028, -0.042), (0.0, 0.165, -0.022), 0.0125),
        # K-truss stiffening cross-braces
        ((0.028, 0.095, 0.032), (-0.028, 0.095, -0.032), 0.0075),
        ((-0.028, 0.095, 0.032), (0.028, 0.095, -0.032), 0.0075),
    ]
    for p1, p2, r in struts:
        add_tube(parts, p1, p2, r, sections=20, mat_name="titanium")

    # Hex turnbuckle jam nuts + Heim spherical swivel rod-end housings
    for z_rod, z_end in ((0.034, 0.022), (-0.034, -0.022)):
        for sx in (-1.0, 1.0):
            add_hex_nut(parts, 0.014, 0.008, pos=(sx * 0.018, 0.132, z_rod * 0.8), euler_deg=(82, 0, sx * 22), mat_name="bronze")
        add_cylinder(parts, 0.023, 0.026, pos=(0.0, 0.165, z_end), euler_deg=(90, 0, 0), sections=28, mat_name="anodized")
        add_hollow_ring(parts, 0.011, 0.018, 0.029, pos=(0.0, 0.165, z_end), euler_deg=(90, 0, 0), mat_name="bronze")
        add_socket_bolt(parts, 0.007, 0.008, pos=(0.0, 0.181, z_end), euler_deg=(-90, 0, 0))

    # Braided flex telemetry umbilical routed cleanly from PCB breakout along upper wishbone
    add_spline_cable(
        parts,
        [(0.016, 0.022, 0.0), (0.035, 0.055, 0.025), (0.028, 0.105, 0.035), (0.010, 0.155, 0.028)],
        radius=0.0042,
        mat_name="silicon_ic",
        boot_mat_name="gold_kapton",
        clamp_indices=(12, 24),
    )

    return export_assembly(parts, out_dir / "leg_wishbone_arm", "WishboneArm")


def build_hip_gimbal(out_dir: Path):
    """Harmonic-drive hip pitch gearbox w/ exposed flexspline, copper coils, bearings & limit switches."""
    parts: List[trimesh.Trimesh] = []

    # Main cross-roller angular bearing turret + exposed 14-ball raceway on front side (+Y)
    add_cylinder(parts, 0.045, 0.054, pos=(0.0, -0.006, 0.0), euler_deg=(90, 0, 0), sections=40, mat_name="anodized")
    add_bearing_assembly(parts, 0.022, 0.044, 0.016, num_balls=14, pos=(0.0, 0.028, 0.0), euler_deg=(90, 0, 0))
    add_hollow_ring(parts, 0.040, 0.046, 0.012, pos=(0.0, 0.029, 0.0), euler_deg=(90, 0, 0), mat_name="gold_kapton")
    add_bolt_circle(parts, 0.033, 10, 0.003, 0.068, pos=(0.0, -0.002, 0.0), euler_deg=(90, 0, 0), mat_name="bolt_dark")

    # Aft cantilevered Harmonic-Drive + Vented BLDC Motor Drum (-X direction)
    # Cutaway Circular Spline + Flexspline Spur Ring around x = -0.038
    add_internal_ring_gear(parts, 0.030, 0.039, 32, 0.016, pos=(-0.032, 0.0, 0.0), euler_deg=(0, 90, 0), mat_name="anodized")
    add_spur_gear(parts, 0.025, 28, 0.018, bore_radius=0.012, pos=(-0.032, 0.0, 0.0), euler_deg=(0, 90, 0), mat_name="bronze")
    add_bearing_assembly(parts, 0.010, 0.020, 0.012, num_balls=10, pos=(-0.032, 0.0, 0.0), euler_deg=(0, 90, 0))

    # Vented Stator Housing revealing 12 copper coil pole shoes at x = -0.065
    add_cylinder(parts, 0.016, 0.056, pos=(-0.065, 0.0, 0.0), euler_deg=(0, 90, 0), sections=24, mat_name="chrome")
    for k in range(12):
        ang = math.radians(k * 30.0)
        cy = 0.024 * math.cos(ang)
        cz = 0.024 * math.sin(ang)
        add_box(parts, (0.034, 0.011, 0.009), pos=(-0.064, cy, cz), euler_deg=(k * 30.0, 0, 0), mat_name="copper")
    # Slotted stator cooling ribs / end-bells
    add_hollow_ring(parts, 0.026, 0.036, 0.010, pos=(-0.044, 0.0, 0.0), euler_deg=(0, 90, 0), mat_name="titanium")
    add_hollow_ring(parts, 0.026, 0.036, 0.012, pos=(-0.086, 0.0, 0.0), euler_deg=(0, 90, 0), mat_name="anodized")
    add_cylinder(parts, 0.037, 0.016, pos=(-0.098, 0.0, 0.0), euler_deg=(0, 90, 0), sections=32, mat_name="anodized")

    # Rear optical rotary encoder disc + MIL connector on -X cap
    add_spur_gear(parts, 0.022, 24, 0.004, bore_radius=0.008, pos=(-0.108, 0.0, 0.0), euler_deg=(0, 90, 0), mat_name="chrome")
    add_cylinder(parts, 0.011, 0.014, pos=(-0.114, 0.0, -0.014), euler_deg=(0, 90, 0), sections=16, mat_name="gold_kapton")
    add_connector_pins(parts, 2, 3, 0.0035, 0.0035, 0.001, 0.006, pos=(-0.121, 0.0, -0.014), euler_deg=(0, 90, 0))

    # Vertical Telescoping Actuator Barrel + Top Thrust Bearing Head
    add_cylinder(parts, 0.031, 0.255, pos=(0.0, 0.0, 0.012), sections=40, mat_name="titanium")
    # External reinforcing longitudinal cooling ribs on actuator cylinder
    for sy_r in (-1.0, 1.0):
        add_chamfered_box(parts, (0.012, 0.008, 0.19), chamfer=0.002, pos=(0.0, 0.031 * sy_r, 0.012), mat_name="anodized")

    # Top brushless screw-drive motor head + stacked heatsink rings + 8 bolts
    add_bearing_assembly(parts, 0.014, 0.034, 0.016, num_balls=12, pos=(0.0, 0.0, 0.140))
    add_cylinder(parts, 0.039, 0.044, pos=(0.0, 0.0, 0.170), sections=36, mat_name="anodized")
    for z_vane in (0.156, 0.166, 0.176, 0.186):
        add_torus_ring(parts, 0.040, 0.0025, pos=(0.0, 0.0, z_vane), mat_name="copper")
    add_bolt_circle(parts, 0.029, 8, 0.003, 0.050, pos=(0.0, 0.0, 0.170), mat_name="bolt_dark")

    # Twin linear bearing side guide sleeves + bronze wiper rings (x = +-0.032)
    for x_slv in (-0.032, 0.032):
        add_chamfered_box(parts, (0.028, 0.034, 0.175), chamfer=0.003, pos=(x_slv, 0.0, -0.024), mat_name="anodized")
        add_torus_ring(parts, 0.013, 0.003, pos=(x_slv, 0.0, -0.114), mat_name="bronze")
        add_torus_ring(parts, 0.013, 0.003, pos=(x_slv, 0.0, 0.066), mat_name="bronze")

    # Optical/Magnetic Linear Encoder Scale Strip + Upper/Lower Hall Limit Switches
    add_box(parts, (0.012, 0.004, 0.21), pos=(0.0, -0.033, 0.01), mat_name="gold_kapton")
    for z_sw in (0.088, -0.095):
        add_chamfered_box(parts, (0.022, 0.014, 0.016), chamfer=0.002, pos=(0.018, -0.035, z_sw), mat_name="pcb_emerald")
        add_box(parts, (0.008, 0.008, 0.007), pos=(0.018, -0.041, z_sw), mat_name="silicon_ic")

    # Lower Structural Mounting Collar w/ 4 corner bolts
    add_chamfered_box(parts, (0.098, 0.054, 0.024), chamfer=0.004, pos=(0.0, 0.0, -0.115), mat_name="anodized")
    for sx in (-0.042, 0.042):
        for sy in (-0.018, 0.018):
            add_socket_bolt(parts, 0.0028, 0.004, pos=(sx, sy, -0.128), euler_deg=(180, 0, 0))

    return export_assembly(parts, out_dir / "leg_hip_gimbal", "HipGimbal")


def build_acme_screw(out_dir: Path):
    """Precision Tr16x4 helical ACME lead screw + thrust bearing stack + flanged bronze nut."""
    parts: List[trimesh.Trimesh] = []

    add_helical_acme_screw(
        parts,
        core_radius=0.0086,
        outer_radius=0.0118,
        length=0.335,
        pitch=0.0085,
        pos=(0.0, 0.0, -0.01),
        sections_per_turn=40,
        mat_name="chrome",
    )

    # Top thrust bearing & drive coupling spline collar
    add_cylinder(parts, 0.014, 0.024, pos=(0.0, 0.0, 0.155), sections=24, mat_name="chrome")
    add_bearing_assembly(parts, 0.013, 0.026, 0.012, num_balls=10, pos=(0.0, 0.0, 0.140))

    # SAE 660 Phosphor-Bronze Self-Locking Lead Nut w/ Anti-Backlash Collar + Grease Nipple
    add_cylinder(parts, 0.020, 0.032, pos=(0.0, 0.0, -0.066), sections=32, mat_name="bronze")
    add_cylinder(parts, 0.029, 0.010, pos=(0.0, 0.0, -0.052), sections=32, mat_name="bronze")
    add_hollow_ring(parts, 0.013, 0.022, 0.008, pos=(0.0, 0.0, -0.084), mat_name="anodized")
    # 6 flange bolts + copper lubrication Zerk fitting
    add_bolt_circle(parts, 0.023, 6, 0.0025, 0.014, pos=(0.0, 0.0, -0.052), mat_name="bolt_dark")
    add_cylinder(parts, 0.0035, 0.012, pos=(0.022, 0.0, -0.068), euler_deg=(0, 90, 0), sections=12, mat_name="copper")

    # Bottom elastomer travel stop bumper + stainless retainer washer
    add_cylinder(parts, 0.016, 0.012, pos=(0.0, 0.0, -0.172), sections=24, mat_name="silicon_ic")
    add_hex_nut(parts, 0.012, 0.006, pos=(0.0, 0.0, -0.180), mat_name="chrome")

    return export_assembly(parts, out_dir / "leg_acme_screw", "AcmeLeadScrew")


def build_guide_carriage(out_dir: Path):
    """Twin Ø16 mm hardened guide shafts, LM12UU ball bushings w/ wipers, CNC bridge & Hall readhead."""
    parts: List[trimesh.Trimesh] = []

    for x_r in (-0.032, 0.032):
        # Precision ground linear rail
        add_cylinder(parts, 0.008, 0.275, pos=(x_r, 0.0, 0.004), sections=28, mat_name="chrome")
        add_torus_ring(parts, 0.0085, 0.0018, pos=(x_r, 0.0, 0.138), mat_name="bronze")
        # Pillow block housing + top/bottom dust wiper seals + grease port
        add_chamfered_box(parts, (0.030, 0.034, 0.036), chamfer=0.003, pos=(x_r, 0.0, -0.104), mat_name="anodized")
        add_torus_ring(parts, 0.010, 0.0025, pos=(x_r, 0.0, -0.086), mat_name="silicon_ic")
        add_torus_ring(parts, 0.010, 0.0025, pos=(x_r, 0.0, -0.122), mat_name="silicon_ic")
        add_cylinder(parts, 0.0028, 0.009, pos=(x_r * 1.48, 0.0, -0.104), euler_deg=(0, 90, 0), sections=12, mat_name="bronze")

    # Stepped CNC H-bridge carriage tying central screw nut to twin rails cleanly above -0.140 m
    add_chamfered_box(parts, (0.098, 0.046, 0.022), chamfer=0.004, pos=(0.0, 0.0, -0.122), mat_name="titanium")
    add_bolt_circle(parts, 0.019, 6, 0.0026, 0.026, pos=(0.0, 0.0, -0.122), mat_name="bolt_dark")

    # Optical/Magnetic Linear Encoder Readhead PCB mounted on -Y carriage face
    add_chamfered_box(parts, (0.030, 0.010, 0.022), chamfer=0.002, pos=(0.0, -0.028, -0.122), mat_name="pcb_emerald")
    add_ic_package(parts, (0.010, 0.004, 0.010), pos=(0.0, -0.034, -0.122), euler_deg=(90, 0, 0), pins_per_side=4)

    return export_assembly(parts, out_dir / "leg_guide_carriage", "GuideCarriage")


def build_wheel_fork(out_dir: Path):
    """Truss-ribbed U-fork knuckle + cutaway planetary gear reduction stage + torque strain collar."""
    parts: List[trimesh.Trimesh] = []

    # Stepped CNC billet top bridge yoke (clears 0.125 m wheel radius)
    add_chamfered_box(parts, (0.084, 0.168, 0.020), chamfer=0.004, pos=(0.0, 0.0, -0.128), mat_name="anodized")
    for sy in (-0.068, 0.068):
        add_socket_bolt(parts, 0.0035, 0.005, pos=(0.026, sy, -0.118))
        add_socket_bolt(parts, 0.0035, 0.005, pos=(-0.026, sy, -0.118))

    # Tapered dual truss fork cheeks (y = +-0.072 m) down to axle (z = -0.265 m)
    for sy in (-1.0, 1.0):
        yc = 0.072 * sy
        add_chamfered_box(parts, (0.056, 0.015, 0.145), chamfer=0.003, pos=(0.0, yc, -0.198), mat_name="titanium")
        # Angled stiffening gusset rib
        add_tube(parts, (0.020, yc, -0.138), (0.0, yc, -0.258), 0.007, mat_name="anodized")
        add_tube(parts, (-0.020, yc, -0.138), (0.0, yc, -0.258), 0.007, mat_name="anodized")
        # Bearing boss + 6-bolt cap
        add_cylinder(parts, 0.032, 0.024, pos=(0.0, 0.075 * sy, -0.265), euler_deg=(90, 0, 0), sections=32, mat_name="anodized")
        add_bolt_circle(parts, 0.024, 6, 0.0024, 0.028, pos=(0.0, 0.075 * sy, -0.265), euler_deg=(90, 0, 0), mat_name="bolt_dark")

    # Exposed In-Wheel Planetary Gearbox + Copper Stator Assembly on +Y side (y = 0.054..0.068)
    add_internal_ring_gear(parts, 0.034, 0.041, 30, 0.014, pos=(0.0, 0.056, -0.265), euler_deg=(90, 0, 0), mat_name="anodized")
    add_spur_gear(parts, 0.012, 12, 0.014, bore_radius=0.006, pos=(0.0, 0.056, -0.265), euler_deg=(90, 0, 0), mat_name="chrome")
    for k in range(3):
        ang = math.radians(k * 120.0 + 18.0)
        px = 0.0225 * math.cos(ang)
        pz = -0.265 + 0.0225 * math.sin(ang)
        add_spur_gear(parts, 0.010, 10, 0.014, bore_radius=0.0035, pos=(px, 0.056, pz), euler_deg=(90, 0, 0), mat_name="bronze")

    # Visible copper stator windings on opposite cheek (-Y)
    for k in range(10):
        ang = math.radians(k * 36.0)
        add_box(parts, (0.008, 0.010, 0.008), pos=(0.022 * math.cos(ang), -0.056, -0.265 + 0.022 * math.sin(ang)), euler_deg=(0, k * 36.0, 0), mat_name="copper")

    # Ground wheel axle shaft + gold torque-sensor strain-gauge telemetry slip ring
    add_cylinder(parts, 0.013, 0.168, pos=(0.0, 0.0, -0.265), euler_deg=(90, 0, 0), sections=28, mat_name="chrome")
    add_hollow_ring(parts, 0.014, 0.020, 0.016, pos=(0.0, -0.072, -0.265), euler_deg=(90, 0, 0), mat_name="gold_kapton")

    return export_assembly(parts, out_dir / "leg_wheel_fork", "WheelFork")


def build_grouser_wheel(out_dir: Path):
    """0.25 m Mars Perseverance/OSR titanium wheel w/ beadlock bolts, spiral spokes & riveted chevron cleats."""
    parts: List[trimesh.Trimesh] = []

    # Stepped rim barrel + dual titanium sidewall beadlock rings + 12 bolts/side
    add_cylinder(parts, 0.117, 0.098, pos=(0.0, 0.0, 0.0), euler_deg=(90, 0, 0), sections=56, mat_name="silicon_ic")
    add_hollow_ring(parts, 0.096, 0.119, 0.008, pos=(0.0, 0.049, 0.0), euler_deg=(90, 0, 0), sections=48, mat_name="titanium")
    add_hollow_ring(parts, 0.096, 0.119, 0.008, pos=(0.0, -0.049, 0.0), euler_deg=(90, 0, 0), sections=48, mat_name="titanium")
    add_bolt_circle(parts, 0.108, 12, 0.0024, 0.108, pos=(0.0, 0.0, 0.0), euler_deg=(90, 0, 0), mat_name="bolt_dark")

    # Planetary central drive hub + Braycote fill plug + 8 socket fasteners
    add_cylinder(parts, 0.044, 0.116, pos=(0.0, 0.0, 0.0), euler_deg=(90, 0, 0), sections=36, mat_name="anodized")
    add_cylinder(parts, 0.016, 0.124, pos=(0.0, 0.0, 0.0), euler_deg=(90, 0, 0), sections=24, mat_name="bronze")
    add_bolt_circle(parts, 0.032, 8, 0.0028, 0.120, pos=(0.0, 0.0, 0.0), euler_deg=(90, 0, 0), mat_name="bolt_dark")

    # 6 spiral Ti/copper flexure spokes + hub root clamp shoes
    for k in range(6):
        ang = k * 60.0 + 15.0
        rad = math.radians(ang)
        cx = 0.068 * math.cos(rad)
        cz = 0.068 * math.sin(rad)
        add_chamfered_box(parts, (0.060, 0.088, 0.0085), chamfer=0.002, pos=(cx, 0.0, cz), euler_deg=(0.0, -ang + 25.0, 0.0), mat_name="copper")
        add_chamfered_box(parts, (0.016, 0.092, 0.014), chamfer=0.002, pos=(0.046 * math.cos(rad), 0.0, 0.046 * math.sin(rad)), euler_deg=(0.0, -ang, 0.0), mat_name="titanium")

    # 18 bevelled chevron Mars grousers w/ 36 countersunk rivets (outer R = 0.125 m)
    for k in range(18):
        ang = k * 20.0
        rad = math.radians(ang)
        gx = 0.121 * math.cos(rad)
        gz = 0.121 * math.sin(rad)
        add_box(parts, (0.0085, 0.045, 0.011), pos=(gx, 0.024, gz), euler_deg=(15.0, -ang, 0.0), mat_name="titanium")
        add_box(parts, (0.0085, 0.045, 0.011), pos=(gx, -0.024, gz), euler_deg=(-15.0, -ang, 0.0), mat_name="titanium")
        rx = 0.1235 * math.cos(rad)
        rz = 0.1235 * math.sin(rad)
        add_cylinder(parts, 0.002, 0.006, pos=(rx, 0.025, rz), euler_deg=(0, 90 - ang, 0), sections=8, mat_name="chrome")
        add_cylinder(parts, 0.002, 0.006, pos=(rx, -0.025, rz), euler_deg=(0, 90 - ang, 0), sections=8, mat_name="chrome")

    return export_assembly(parts, out_dir / "leg_grouser_wheel", "GrouserWheel")


def build_leg_cable_harness(out_dir: Path):
    """Braided 3D umbilical power & encoder harness looping from hip motor down leg to wheel fork."""
    parts: List[trimesh.Trimesh] = []

    # Dynamic flex cable from Hip Rear MIL Connector (-0.114, 0, -0.014) -> Carriage Readhead -> Wheel Fork Torque Ring
    add_spline_cable(
        parts,
        [
            (-0.114, 0.0, -0.014),
            (-0.128, -0.022, -0.055),
            (-0.088, -0.048, -0.105),
            (-0.042, -0.046, -0.145),
            (-0.032, -0.068, -0.195),
            (-0.015, -0.072, -0.255),
        ],
        radius=0.0046,
        samples=48,
        mat_name="silicon_ic",
        boot_mat_name="gold_kapton",
        clamp_indices=(12, 26, 38),
    )

    # Secondary screw-head motor harness loop along +X cylinder rib -> top motor head -> hip bulkhead
    add_spline_cable(
        parts,
        [
            (0.034, -0.015, 0.165),
            (0.056, -0.030, 0.115),
            (0.052, -0.036, 0.045),
            (0.026, -0.038, -0.030),
        ],
        radius=0.0038,
        samples=32,
        mat_name="copper",
        boot_mat_name="anodized",
        clamp_indices=(10, 22),
    )

    # MIL-DTL-38999 circular plug shell at wheel-fork termination
    add_cylinder(parts, 0.011, 0.018, pos=(-0.015, -0.072, -0.250), euler_deg=(15, 0, 0), sections=20, mat_name="anodized")
    add_torus_ring(parts, 0.0115, 0.002, pos=(-0.015, -0.072, -0.255), euler_deg=(15, 0, 0), mat_name="gold_kapton")

    return export_assembly(parts, out_dir / "leg_cable_harness", "LegCableHarness")


def build_all_leg_parts(out_dir: Path) -> Tuple[Dict[str, int], Dict[str, Dict[str, str]]]:
    stats: Dict[str, int] = {}
    subparts: Dict[str, Dict[str, str]] = {}
    _record(stats, subparts, "leg_wishbone_arm", build_wishbone_arm(out_dir))
    _record(stats, subparts, "leg_hip_gimbal", build_hip_gimbal(out_dir))
    _record(stats, subparts, "leg_acme_screw", build_acme_screw(out_dir))
    _record(stats, subparts, "leg_guide_carriage", build_guide_carriage(out_dir))
    _record(stats, subparts, "leg_wheel_fork", build_wheel_fork(out_dir))
    _record(stats, subparts, "leg_grouser_wheel", build_grouser_wheel(out_dir))
    _record(stats, subparts, "leg_cable_harness", build_leg_cable_harness(out_dir))
    return stats, subparts


if __name__ == "__main__":
    counts, _ = build_all_leg_parts(Path(__file__).resolve().parents[1] / "meshes")
    print("Built articulated leg CAD meshes:", counts)
