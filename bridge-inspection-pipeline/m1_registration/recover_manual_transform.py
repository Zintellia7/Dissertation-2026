"""Recover the rigid transform from the scaled cloud to the manual alignment.

01_bridge_scaled_4.568.ply and 02_bridge_manual_aligned.ply contain the same
points in the same order. The 4x4 matrix maps scaled coordinates, in metres,
onto the manually aligned cloud:

    p_aligned = R @ p_scaled + t
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import open3d as o3d

ROOT = Path(__file__).resolve().parents[1]
SCALED_PATH = ROOT / "Data" / "01_bridge_scaled_4.568.ply"
ALIGNED_PATH = ROOT / "Data" / "02_bridge_manual_aligned.ply"
MATRIX_PATH = ROOT / "outputs" / "manual_alignment_recovered.npy"
MATRIX_TEXT_PATH = ROOT / "outputs" / "manual_alignment_recovered.txt"

CESIUM_TO_UNREAL = np.array(
    [
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.0, 1.0, 0.0],
    ]
)


def rigid_transform(source: np.ndarray, target: np.ndarray) -> np.ndarray:
    source_mean = source.mean(axis=0)
    target_mean = target.mean(axis=0)
    covariance = (source - source_mean).T @ (target - target_mean)
    u, _, vt = np.linalg.svd(covariance)
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0:
        vt[-1, :] *= -1
        rotation = vt.T @ u.T
    translation = target_mean - rotation @ source_mean
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = translation
    return transform


def unreal_rotator(rotation: np.ndarray) -> tuple[float, float, float]:
    roll = math.degrees(math.atan2(rotation[2, 1], rotation[2, 2]))
    pitch = math.degrees(math.atan2(-rotation[2, 0], math.hypot(rotation[0, 0], rotation[1, 0])))
    yaw = math.degrees(math.atan2(rotation[1, 0], rotation[0, 0]))
    return roll, pitch, yaw


def main() -> None:
    source = np.asarray(o3d.io.read_point_cloud(str(SCALED_PATH)).points)
    target = np.asarray(o3d.io.read_point_cloud(str(ALIGNED_PATH)).points)
    if source.shape != target.shape:
        raise ValueError(f"Point counts differ: {len(source)} and {len(target)}")

    transform = rigid_transform(source, target)
    predicted = (transform[:3, :3] @ source.T).T + transform[:3, 3]
    error = np.linalg.norm(predicted - target, axis=1)
    rmse = float(np.sqrt(np.mean(error**2)))

    MATRIX_PATH.parent.mkdir(parents=True, exist_ok=True)
    np.save(MATRIX_PATH, transform)
    np.savetxt(MATRIX_TEXT_PATH, transform, fmt="%.12f")

    unreal_rotation = CESIUM_TO_UNREAL @ transform[:3, :3] @ CESIUM_TO_UNREAL
    location_cm = 100.0 * (CESIUM_TO_UNREAL @ transform[:3, 3])
    roll, pitch, yaw = unreal_rotator(unreal_rotation)

    print(f"Points: {len(source)}")
    print(f"RMSE of recovered matrix: {rmse:.9f} m")
    print("Transform, scaled cloud to manually aligned cloud:")
    print(np.array2string(transform, precision=12, suppress_small=False))
    print(f"Saved: {MATRIX_PATH}")
    print(f"Saved: {MATRIX_TEXT_PATH}")
    print("\nUnreal values for the scaled mesh, child of CesiumGeoreference")
    print("Red, green, blue match the three boxes in the Transform panel.")
    print(f"{'':<12} {'Red':>12} {'Green':>12} {'Blue':>12}")
    print(
        f"{'Location cm':<12} {location_cm[0]:12.3f} {location_cm[1]:12.3f} {location_cm[2]:12.3f}"
    )
    print(f"{'Rotation deg':<12} {roll:12.6f} {pitch:12.6f} {yaw:12.6f}")
    print(f"{'Scale':<12} {1:12.3f} {1:12.3f} {1:12.3f}")


if __name__ == "__main__":
    main()
