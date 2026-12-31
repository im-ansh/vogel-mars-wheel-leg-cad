"""Master CAD build script: runs inside Blender (`blender -b -P`) or standalone Python."""

from __future__ import annotations

import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from blender_scripts.build_active_wheel_leg import build_all_leg_parts
from blender_scripts.build_gyro_module import build_all_gyro_parts
from blender_scripts.build_stabilizer_module import build_all_stabilizer_parts
from blender_scripts.cad_core import HAS_BPY


def main() -> None:
    meshes_dir = REPO_ROOT / "meshes"
    stats = {}
    subparts = {}

    for builder in (build_all_leg_parts, build_all_gyro_parts, build_all_stabilizer_parts):
        s, sp = builder(meshes_dir)
        stats.update(s)
        subparts.update(sp)

    manifest = {
        "engine": "blender_bpy" if HAS_BPY else "standalone_trimesh",
        "meshes_dir": str(meshes_dir),
        "triangle_counts": stats,
        "material_subparts": subparts,
        "total_triangles": sum(stats.values()),
    }
    (meshes_dir / "cad_manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    print(f"Exported {len(stats)} CAD subassemblies ({manifest['total_triangles']} triangles total).")
    for k, v in stats.items():
        print(f"  - {k}: {v} faces ({len(subparts[k])} materials)")


if __name__ == "__main__":
    main()
