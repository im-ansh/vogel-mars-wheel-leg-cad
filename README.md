# Vogel Mars Active Wheel-Leg, STIM300 Gyroscope & Stabilizing Module CAD

Procedural Blender (`bpy`/`bmesh`) and standalone Python (`trimesh`) CAD repository for the **75 kg Martian Rover Active Wheel-Leg Suspension and Inertial Stabilization System** (Team Vogel).

## Repository Contents
- `blender_scripts/build_active_wheel_leg.py` — 6-part CNC-machined 2-DOF active wheel-leg assembly:
  - `leg_wishbone_arm`: Triangulated Ti-6Al-4V wishbones, gusset brace, spherical Heim joints, bolted chassis clevis
  - `leg_hip_gimbal`: Harmonic-drive hip pitch gearbox, 10-bolt cross-roller turret, finned BLDC motor can, linear barrel
  - `leg_acme_screw`: Precision helical-threaded Ø16 mm ACME trapezoidal lead screw + flanged phosphor-bronze nut
  - `leg_guide_carriage`: Twin hardened linear guide rails + LM12UU pillow-block bearings + carriage bridge
  - `leg_wheel_fork`: Tapered dual-cheek U-fork wheel knuckle + axle bearing bosses
  - `leg_grouser_wheel`: Ø250 mm titanium Mars wheel with 6 curved spiral spring spokes & 18 chevron grousers
- `blender_scripts/build_gyro_module.py` — Tactical MEMS IMU / Gyroscope Module (`STIM300` class):
  - `gyro_stim300_housing`: EMI-shielded billet aluminum enclosure, top heatsink fins, 4 vibration-isolation ears, Micro-D 15-pin aerospace connector
  - `gyro_stim300_core`: Internal 3-axis gimbaled proof-mass rotor flywheel, orthogonal gimbal rings, ceramic carrier PCB & gold wirebond pads
- `blender_scripts/build_stabilizer_module.py` — Active LQR/ADRC Power & Stabilizing Controller Module:
  - `stabilizer_controller_box`: 11-fin radiator enclosure, 4x MIL-DTL-38999 circular bayonet leg-harness connectors, SpaceWire/IMU bulkhead port, copper thermal busbar, elastomer corner feet
- `meshes/` — Exported watertight `.stl` and `.obj` meshes + `cad_manifest.json`
- `urdf/vogel_active_leg_assembly.urdf` — Full URDF linking all exported CAD meshes

## Build Instructions

### Inside Blender (Native `bpy` / `bmesh`)
```bash
blender --background --python blender_scripts/build_all.py
```

### Standalone Python (`trimesh` + `numpy`, no Blender GUI required)
```bash
python -m blender_scripts.build_all
```

## Push to GitHub
```bash
cd vogel-mars-wheel-leg-cad
gh repo create vogel-mars-wheel-leg-cad --public --source=. --remote=origin --push
```
