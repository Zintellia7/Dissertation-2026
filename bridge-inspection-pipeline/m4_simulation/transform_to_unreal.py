"""Turn the manual alignment matrix into Unreal actor values.

The matrix in outputs/manual_alignment_recovered.txt moves the scaled bridge
onto the manual alignment, in metres: X east, Y up, Z south.

Cesium for Unreal, in the CesiumGeoreference local frame, uses centimetres:
X east, Y south, Z up. The 90 degree AirSim rotation stays on the
CesiumGeoreference actor. It is not added to the bridge mesh.

The imported bridge uses local X = file Z, local Y = file X, local Z = -file Y.
MESH_SCALE is 4.568 when that mesh is the unscaled bridge. The matrix itself
has no extra scale, because it was solved from 01_bridge_scaled_4.568.ply.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
TRANSFORM_PATH = ROOT / "outputs" / "manual_alignment_recovered.txt"
MESH_AXES = "bridge"
MESH_SCALE = 4.568

# Cesium (x east, y up, z south) -> Unreal local (x east, y south, z up)
CESIUM_TO_UNREAL = np.array(
    [
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.0, 1.0, 0.0],
    ]
)


def main() -> None:
    from cloudcompare_to_unreal import load_matrix, print_panel, to_unreal

    if not TRANSFORM_PATH.is_file():
        raise SystemExit(f"Matrix file not found: {TRANSFORM_PATH}")
    matrix = load_matrix(TRANSFORM_PATH)
    result = to_unreal(matrix, mesh_axes=MESH_AXES, mesh_scale=MESH_SCALE)
    print_panel(TRANSFORM_PATH, MESH_AXES, result)


if __name__ == "__main__":
    main()
