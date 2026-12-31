"""Render multi-material MuJoCo studio CAD plates for Leg, Cutaway, Gyro, and Stabilizer."""

from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Dict, List, Tuple

import mujoco
from PIL import Image

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from blender_scripts.cad_core import MATERIAL_PALETTE

MESH_DIR = REPO_ROOT / "meshes"
OUT_DIR = REPO_ROOT / "preview_renders"


def _mujoco_materials_xml() -> str:
    lines = []
    for name, (rgba, metallic, roughness) in MATERIAL_PALETTE.items():
        r, g, b, _ = [c / 255.0 for c in rgba]
        spec = max(0.08, 0.85 * metallic)
        shine = max(0.15, 1.0 - roughness)
        refl = 0.06 if metallic > 0.7 else 0.01
        lines.append(
            f'    <material name="mat_{name}" rgba="{r:.3f} {g:.3f} {b:.3f} 1" '
            f'specular="{spec:.2f}" shininess="{shine:.2f}" reflectance="{refl:.2f}"/>'
        )
    return "\n".join(lines)


def _mesh_assets_and_geoms(
    manifest: dict,
    placements: List[Tuple[str, Tuple[float, float, float], Tuple[float, float, float]]],
) -> Tuple[str, str]:
    subparts = manifest["material_subparts"]
    assets: List[str] = []
    geoms: List[str] = []
    seen_meshes = set()

    for idx, (stem, pos, euler) in enumerate(placements):
        sp_dict: Dict[str, str] = subparts[stem]
        px, py, pz = pos
        rx, ry, rz = euler
        for mat_tag, rel_path in sp_dict.items():
            mesh_id = f"{stem}__{mat_tag}"
            if mesh_id not in seen_meshes:
                seen_meshes.add(mesh_id)
                assets.append(f'    <mesh name="{mesh_id}" file="{(MESH_DIR / rel_path).as_posix()}"/>')
            geoms.append(
                f'    <geom name="g_{idx}_{mesh_id}" type="mesh" mesh="{mesh_id}" '
                f'material="mat_{mat_tag}" pos="{px:.4f} {py:.4f} {pz:.4f}" '
                f'euler="{rx:.1f} {ry:.1f} {rz:.1f}"/>'
            )
    return "\n".join(assets), "\n".join(geoms)


def _render_scene(xml: str, out_png: Path, lookat, dist: float, azim: float, elev: float) -> None:
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    r = mujoco.Renderer(m, height=960, width=1280)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = lookat
    cam.distance = dist
    cam.azimuth = azim
    cam.elevation = elev
    r.update_scene(d, camera=cam)
    img = r.render()
    r.close()
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    Image.fromarray(img).save(out_png)
    print("Saved CAD preview:", out_png)


def _wrap_studio_xml(assets_xml: str, geoms_xml: str) -> str:
    return f"""<mujoco>
  <visual>
    <global offwidth="1280" offheight="960"/>
    <quality shadowsize="4096"/>
    <headlight active="1" ambient="0.34 0.35 0.38" diffuse="0.55 0.56 0.60" specular="0.35 0.35 0.35"/>
  </visual>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.16 0.18 0.22" rgb2="0.08 0.09 0.11" width="256" height="256"/>
{_mujoco_materials_xml()}
{assets_xml}
  </asset>
  <worldbody>
    <light pos="1.2 -1.4 1.8" dir="-0.45 0.55 -0.70" directional="true" diffuse="0.92 0.90 0.88" specular="0.5 0.5 0.5"/>
    <light pos="-1.4 1.2 0.8" dir="0.60 -0.50 -0.45" directional="true" diffuse="0.40 0.45 0.52" castshadow="false"/>
{geoms_xml}
  </worldbody>
</mujoco>"""


def main() -> None:
    manifest = json.loads((MESH_DIR / "cad_manifest.json").read_text(encoding="utf-8"))

    # 1. Full assembled 7-part Active Wheel-Leg (Multi-Material)
    leg_placements = [
        ("leg_wishbone_arm", (0.0, -0.18, 0.42), (0, 0, 0)),
        ("leg_hip_gimbal", (0.0, 0.0, 0.42), (0, 0, 0)),
        ("leg_acme_screw", (0.0, 0.0, 0.39), (0, 0, 0)),
        ("leg_guide_carriage", (0.0, 0.0, 0.39), (0, 0, 0)),
        ("leg_wheel_fork", (0.0, 0.0, 0.39), (0, 0, 0)),
        ("leg_grouser_wheel", (0.0, 0.0, 0.125), (0, 0, 0)),
        ("leg_cable_harness", (0.0, 0.0, 0.42), (0, 0, 0)),
    ]
    ax, gx = _mesh_assets_and_geoms(manifest, leg_placements)
    _render_scene(_wrap_studio_xml(ax, gx), OUT_DIR / "cad_active_wheel_leg.png", [0.0, -0.04, 0.305], 0.88, 134.0, -15.0)

    # 2. Exploded / Close-up Cutaway highlighting Harmonic, Coils, Planetary Stage & Lead Nut
    cut_placements = [
        ("leg_wishbone_arm", (0.0, -0.22, 0.42), (0, 0, 0)),
        ("leg_hip_gimbal", (0.0, 0.0, 0.42), (0, 0, 0)),
        ("leg_acme_screw", (0.0, 0.08, 0.36), (0, 0, 0)),
        ("leg_guide_carriage", (0.0, 0.0, 0.35), (0, 0, 0)),
        ("leg_wheel_fork", (0.0, 0.0, 0.35), (0, 0, 0)),
        ("leg_grouser_wheel", (0.0, -0.14, 0.085), (0, 0, 0)),
        ("leg_cable_harness", (0.0, 0.0, 0.42), (0, 0, 0)),
    ]
    ax, gx = _mesh_assets_and_geoms(manifest, cut_placements)
    _render_scene(_wrap_studio_xml(ax, gx), OUT_DIR / "cad_leg_exploded_cutaway.png", [-0.01, -0.02, 0.30], 0.84, 46.0, -14.0)

    # 3. STIM300 Gyroscope Housing (Micro-D 15-pin + Kapton) + Exposed MEMS PCBA & Gimbal Rotor
    gyro_placements = [
        ("gyro_stim300_housing", (-0.070, 0.0, 0.0), (0, 0, 145)),
        ("gyro_stim300_core", (0.068, 0.0, 0.008), (0, 0, 12)),
    ]
    ax, gx = _mesh_assets_and_geoms(manifest, gyro_placements)
    _render_scene(_wrap_studio_xml(ax, gx), OUT_DIR / "cad_gyro_module.png", [0.0, 0.0, 0.022], 0.28, 138.0, -28.0)

    # 4. Finned LQR/ADRC Stabilizer Controller Box + Exposed Internal Power & MCU PCBA
    stab_placements = [
        ("stabilizer_controller_box", (-0.135, 0.0, 0.0), (0, 0, 10)),
        ("stabilizer_internal_pcba", (0.145, 0.0, 0.012), (0, 0, -10)),
    ]
    ax, gx = _mesh_assets_and_geoms(manifest, stab_placements)
    _render_scene(_wrap_studio_xml(ax, gx), OUT_DIR / "cad_stabilizer_module.png", [0.0, 0.0, 0.028], 0.59, 135.0, -29.0)


if __name__ == "__main__":
    main()
