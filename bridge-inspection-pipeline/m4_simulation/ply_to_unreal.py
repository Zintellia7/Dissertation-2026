"""Print Unreal location, rotation, and scale for two bridge clouds.

The clouds must contain the same points in the same order. The printed
transform moves the first cloud onto the second:

    p_second = R @ p_first + t

Run from the project folder:

    python m4_simulation/ply_to_unreal.py
    python m4_simulation/ply_to_unreal.py Data/01_bridge_scaled_4.568.ply outputs/bridge_icp_refined.ply

The CesiumGeoreference yaw of +90 degrees is not included.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import open3d as o3d

from cloudcompare_to_unreal import print_panel, to_unreal

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SOURCE = ROOT / "Data" / "01_bridge_scaled_4.568.ply"
DEFAULT_TARGET = ROOT / "outputs" / "bridge_icp_refined.ply"


def load_points(path: Path) -> np.ndarray:
    cloud = o3d.io.read_point_cloud(str(path))
    points = np.asarray(cloud.points)
    if len(points) == 0:
        raise ValueError(f"No points in {path}")
    return points


def rigid_transform(source: np.ndarray, target: np.ndarray) -> np.ndarray:
    source_mean = source.mean(axis=0)
    target_mean = target.mean(axis=0)
    covariance = (source - source_mean).T @ (target - target_mean)
    left, _, right = np.linalg.svd(covariance)
    rotation = right.T @ left.T
    if np.linalg.det(rotation) < 0.0:
        right = right.copy()
        right[-1, :] *= -1.0
        rotation = right.T @ left.T
    translation = target_mean - rotation @ source_mean
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = translation
    return transform


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Turn two ordered bridge clouds into Unreal location, rotation, and scale."
    )
    parser.add_argument("source", nargs="?", default=str(DEFAULT_SOURCE), help="Cloud to move.")
    parser.add_argument("target", nargs="?", default=str(DEFAULT_TARGET), help="Cloud it lands on.")
    parser.add_argument(
        "--mesh-scale",
        type=float,
        default=1.0,
        help="Extra uniform scale when the source mesh in Unreal is not already scaled.",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> None:
    args = parse_args(sys.argv[1:] if argv is None else argv)
    source_path = Path(args.source)
    target_path = Path(args.target)
    if not source_path.is_file():
        raise SystemExit(f"Cloud not found: {source_path}")
    if not target_path.is_file():
        raise SystemExit(f"Cloud not found: {target_path}")

    source = load_points(source_path)
    target = load_points(target_path)
    if source.shape != target.shape:
        raise SystemExit(f"Point counts differ: {len(source)} and {len(target)}")

    transform = rigid_transform(source, target)
    predicted = (transform[:3, :3] @ source.T).T + transform[:3, 3]
    error = np.linalg.norm(predicted - target, axis=1)
    rmse = float(np.sqrt(np.mean(error**2)))

    result = to_unreal(transform, mesh_axes="bridge", mesh_scale=args.mesh_scale)
    print(f"From: {source_path}")
    print(f"Onto: {target_path}")
    print(f"Points: {len(source)}")
    print(f"Fit: {rmse:.9f} m")
    print_panel(target_path, "bridge", result)


if __name__ == "__main__":
    main()
