from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
import open3d as o3d
import yaml

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from m1_registration.coarse_align import (  # noqa: E402
    ALIGNED_OUTPUT_PATH,
    SOURCE_PATH,
    estimate_coarse_transform,
)
from m1_registration.icp_refine import run_icp  # noqa: E402


def _json_ready(value):
    if isinstance(value, dict):
        return {str(key): _json_ready(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_ready(item) for item in value]
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, (np.floating, np.integer)):
        return value.item()
    return value


def _resolve(root: Path, path_value: str) -> Path:
    path = Path(path_value)
    if path.is_absolute():
        return path
    return root / path


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="config.yaml")
    args = parser.parse_args()

    config_path = Path(args.config).resolve()
    cfg = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    root = config_path.parent
    out_dir = _resolve(root, cfg["data"]["output_dir"])
    out_dir.mkdir(parents=True, exist_ok=True)

    configured_source = _resolve(root, cfg["data"]["ply_path"])
    source = configured_source if configured_source.exists() else Path(SOURCE_PATH)
    if not configured_source.exists():
        print(f"Config source not found, using {source}")
    target = _resolve(root, cfg["data"]["cesium_ref_mesh"].replace(".obj", ".ply"))
    max_iterations = int(cfg["registration"]["icp_max_iterations"])

    coarse_t, coarse_metrics, aligned = estimate_coarse_transform(
        source_path=str(source),
        target_path=str(target),
    )
    coarse_cloud_path = Path(ALIGNED_OUTPUT_PATH)
    coarse_cloud_path.parent.mkdir(parents=True, exist_ok=True)
    if not o3d.io.write_point_cloud(str(coarse_cloud_path), aligned):
        raise RuntimeError(f"Failed to write coarse cloud: {coarse_cloud_path}")

    try:
        icp_t, icp_metrics, _, _ = run_icp(
            source_path=str(coarse_cloud_path),
            target_path=str(target),
            max_iterations=max_iterations,
        )
        transform = icp_t @ coarse_t
        metrics = {"coarse": coarse_metrics, "icp": icp_metrics}
    except Exception as exc:
        transform = np.asarray(coarse_t, dtype=float)
        metrics = {
            "coarse": coarse_metrics,
            "fitness": 0.0,
            "rmse": float("inf"),
            "note": f"ICP skipped: {exc}",
        }
        print(f"ICP skipped: {exc}")

    transform = np.asarray(transform, dtype=float)
    if transform.shape != (4, 4):
        raise ValueError(f"Expected a 4x4 transform, got shape {transform.shape}")

    np.save(out_dir / "transform_matrix.npy", transform)
    (out_dir / "registration_metrics.json").write_text(
        json.dumps(_json_ready(metrics), indent=2),
        encoding="utf-8",
    )
    print(f"Saved {out_dir / 'transform_matrix.npy'}")


if __name__ == "__main__":
    main()
