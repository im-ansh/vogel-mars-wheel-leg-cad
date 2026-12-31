# Vogel Mars Active Wheel-Leg, STIM300 Gyroscope & Stabilizing Module CAD

Procedural multi-material Blender (`bpy`/`bmesh` Principled BSDF) and standalone Python (`trimesh`) CAD repository for the **75 kg Martian Rover Active Wheel-Leg Suspension and Inertial Stabilization System** (Team Vogel).

## Repository Contents
- `blender_scripts/build_active_wheel_leg.py` — 7-part CNC-machined 2-DOF active wheel-leg + harness assembly:
  - `leg_wishbone_arm`: CNC-pocketed bulkhead, ISO socket bolts & dowel pins, double-shear clevis + hex jam nuts, triangulated Ti-6Al-4V A-arms, Heim spherical joints, strain-gauge amplifier breakout PCB, and P-clamped flex umbilical cable
  - `leg_hip_gimbal`: Exposed 14-ball cross-roller angular bearing + gold encoder ring, cutaway harmonic circular spline & bronze flexspline gears, 12 copper BLDC stator coils, rear optical rotary encoder disc + MIL connector, linear encoder strip, dual Hall stroke limit switches, and copper-finned actuator head
  - `leg_acme_screw`: Precision helical Tr16x4 ACME trapezoidal lead screw, angular-contact thrust bearing, keyed spline collar, SAE-660 phosphor-bronze flanged nut w/ copper Zerk fitting & elastomer travel bumper
  - `leg_guide_carriage`: Ground Ø16 mm chrome linear shafts, LM12UU pillow blocks w/ dust-wiper seals, CNC H-bridge carriage & optical/Hall readhead sensor PCB
  - `leg_wheel_fork`: Truss-ribbed dual-cheek U-fork knuckle, exposed in-wheel planetary reduction gearhead (sun + 3 bronze planet gears + internal ring gear + copper stator coils) & torque-sensor strain collar
  - `leg_grouser_wheel`: Ø250 mm Mars wheel w/ dual 12-bolt beadlock rings, 6 spiral Ti/copper flexure spokes, 18 bevelled chevron grousers w/ 36 titanium rivets & sealed Braycote hub cap
  - `leg_cable_harness`: Sculpted 3D dynamic flex-service cable loops spanning hip motor -> readhead -> wheel fork w/ Kapton strain boots, titanium P-clamps & pinned MIL-DTL-38999 motor plug
- `blender_scripts/build_gyro_module.py` — Tactical MEMS IMU / Gyroscope Module (`STIM300` class):
  - `gyro_stim300_housing`: EMI-shielded CNC billet tub w/ O-ring groove, 9-fin lid, 4 Sorbothane shock mounts w/ M3 bolts, barometric purge valve, Kapton thin-film survival heater + RTD patch, and 14-pin Micro-D aerospace connector w/ discrete gold contact pins
  - `gyro_stim300_core`: 6-layer polyimide IMU PCBA w/ QFP DSP package & silver leads, RF shield fence, copper choke, 3-axis ceramic MEMS sensor cube, and 3-axis gimbaled brass proof-mass flywheel w/ jewel pivot screws & optical pickoff bridges
- `blender_scripts/build_stabilizer_module.py` — Active LQR/ADRC Power & Stabilizing Controller Module:
  - `stabilizer_controller_box`: 13-fin skived 7075-T6 radiator enclosure, 4x pinned MIL-DTL-38999 bayonet leg ports, SpaceWire & STIM300 IMU bulkheads w/ gold pin arrays, OLED diagnostic status bezel, copper thermal busbar & elastomer corner shock mounts
  - `stabilizer_internal_pcba`: Exposed internal LQR/ADRC flight-computer & 4-channel BLDC MOSFET H-bridge driver board (rad-hard MCU, 8x TO-263 MOSFETs on copper heat spreader, 4x copper toroidal chokes, DC-link bulk capacitors, shunt resistors & shrouded pin headers)
- `meshes/` — Exported watertight `.stl`/`.obj` meshes + per-material `subparts/` + `cad_manifest.json` (`11` assemblies, `105,696` triangles)
- `urdf/vogel_active_leg_assembly.urdf` — Full URDF assembly linking all exported CAD hardware

## Build Instructions

### Inside Blender (Native `bpy` Principled BSDF Materials)
```bash
blender --background --python blender_scripts/build_all.py
```

### Standalone Python (`trimesh` + `numpy`, no Blender GUI required)
```bash
python -m blender_scripts.build_all
python -m blender_scripts.render_cad_previews
```
