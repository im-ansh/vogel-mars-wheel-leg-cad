"""Render high-res MuJoCo studio previews of the Leg, Gyroscope, and Stabilizer CAD assemblies."""

from __future__ import annotations

from pathlib import Path
import mujoco
from PIL import Image

REPO_ROOT = Path(__file__).resolve().parents[1]
MESH_DIR = REPO_ROOT / "meshes"
OUT_DIR = REPO_ROOT / "preview_renders"


def _render_scene(xml: str, out_png: Path, lookat, dist: float, azim: float, elev: float) -> None:
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    r = mujoco.Renderer(m, height=720, width=960)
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


def main() -> None:
    leg_xml = f"""<mujoco>
  <visual><global offwidth="960" offheight="720"/><headlight active="1" ambient="0.38 0.38 0.40" diffuse="0.7 0.7 0.75"/></visual>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.18 0.20 0.24" rgb2="0.10 0.11 0.13" width="256" height="256"/>
    <mesh name="m_arm" file="{(MESH_DIR / 'leg_wishbone_arm.stl').as_posix()}"/>
    <mesh name="m_hip" file="{(MESH_DIR / 'leg_hip_gimbal.stl').as_posix()}"/>
    <mesh name="m_screw" file="{(MESH_DIR / 'leg_acme_screw.stl').as_posix()}"/>
    <mesh name="m_carr" file="{(MESH_DIR / 'leg_guide_carriage.stl').as_posix()}"/>
    <mesh name="m_fork" file="{(MESH_DIR / 'leg_wheel_fork.stl').as_posix()}"/>
    <mesh name="m_wheel" file="{(MESH_DIR / 'leg_grouser_wheel.stl').as_posix()}"/>
  </asset>
  <worldbody>
    <light pos="1.5 -1.5 2.0" dir="-0.5 0.5 -0.7" directional="true" diffuse="0.9 0.9 0.95"/>
    <geom type="mesh" mesh="m_arm" pos="0 -0.18 0.42" rgba="0.62 0.65 0.69 1"/>
    <geom type="mesh" mesh="m_hip" pos="0 0 0.42" rgba="0.24 0.28 0.34 1"/>
    <geom type="mesh" mesh="m_screw" pos="0 0 0.39" rgba="0.86 0.88 0.92 1"/>
    <geom type="mesh" mesh="m_carr" pos="0 0 0.39" rgba="0.56 0.59 0.64 1"/>
    <geom type="mesh" mesh="m_fork" pos="0 0 0.39" rgba="0.34 0.38 0.44 1"/>
    <geom type="mesh" mesh="m_wheel" pos="0 0 0.125" rgba="0.18 0.20 0.24 1"/>
  </worldbody>
</mujoco>"""
    _render_scene(leg_xml, OUT_DIR / "cad_active_wheel_leg.png", [0.0, -0.04, 0.28], 0.72, 132.0, -16.0)

    gyro_xml = f"""<mujoco>
  <visual><global offwidth="960" offheight="720"/><headlight active="1" ambient="0.40 0.40 0.42" diffuse="0.7 0.7 0.75"/></visual>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.18 0.20 0.24" rgb2="0.10 0.11 0.13" width="256" height="256"/>
    <mesh name="m_box" file="{(MESH_DIR / 'gyro_stim300_housing.stl').as_posix()}"/>
    <mesh name="m_core" file="{(MESH_DIR / 'gyro_stim300_core.stl').as_posix()}"/>
  </asset>
  <worldbody>
    <light pos="1.0 -1.0 1.5" dir="-0.5 0.5 -0.7" directional="true" diffuse="0.9 0.9 0.95"/>
    <geom type="mesh" mesh="m_box" pos="-0.065 0 0" rgba="0.22 0.26 0.32 1"/>
    <geom type="mesh" mesh="m_core" pos="0.065 0 0.005" rgba="0.86 0.68 0.24 1"/>
  </worldbody>
</mujoco>"""
    _render_scene(gyro_xml, OUT_DIR / "cad_gyro_module.png", [0.0, 0.0, 0.02], 0.26, 135.0, -24.0)

    stab_xml = f"""<mujoco>
  <visual><global offwidth="960" offheight="720"/><headlight active="1" ambient="0.40 0.40 0.42" diffuse="0.7 0.7 0.75"/></visual>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.18 0.20 0.24" rgb2="0.10 0.11 0.13" width="256" height="256"/>
    <mesh name="m_stab" file="{(MESH_DIR / 'stabilizer_controller_box.stl').as_posix()}"/>
  </asset>
  <worldbody>
    <light pos="1.0 -1.0 1.5" dir="-0.5 0.5 -0.7" directional="true" diffuse="0.9 0.9 0.95"/>
    <geom type="mesh" mesh="m_stab" pos="0 0 0" rgba="0.24 0.28 0.33 1"/>
  </worldbody>
</mujoco>"""
    _render_scene(stab_xml, OUT_DIR / "cad_stabilizer_module.png", [0.0, 0.0, 0.03], 0.36, 138.0, -24.0)


if __name__ == "__main__":
    main()
