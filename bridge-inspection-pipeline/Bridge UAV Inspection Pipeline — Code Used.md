# Bridge UAV Inspection Pipeline — Code Used

This document collects the code used for the work in *Bridge UAV Inspection Pipeline — Research Roadmap*.

Student: Rhoni Clarke  
Project folder: `C:\Users\Rhoni\Documents\bridge-inspection-pipeline`  
Registration Python: `C:\Users\Rhoni\anaconda3\envs\bridge_pathplanning\python.exe`

The roadmap stages are M1 GIS registration, M2 damage georeferencing, M3 damage-weighted path planning, and M4 AirSim simulation. CloudCompare and Blosm were used for the manual scale, point-pair alignment, and Google 3D Tiles export. Those steps are not Python.

Several registration files are the same program with different input and output paths. The program is printed once. The path each run used is listed under that program.

| Roadmap stage | Code |
|---|---|
| Full pipeline | `pipeline.py`, `config.yaml` |
| M1 coarse alignment | `m1_registration/coarse_align.py` |
| M1 ICP | `m1_registration/icp_refine.py` |
| M1 module runner | `m1_registration/run.py`, `m1_registration/validate.py` |
| M2 red-point extraction | `m2_damage/extract_red_corrosion.py` |
| M2 corrosion clustering | `m2_damage/cluster_corrosion_Semantic.py` |
| M2 GPS export | `m2_damage/export_geojson_semantic.py`, `m2_damage/run.py`, `m2_damage/visualise.py` |
| M3 planning | `m3_planning/run.py` and the planner modules it calls |
| M4 simulation | `m4_simulation/gps_to_ned.py`, `fly.py`, `collect_metrics.py`, `test_drone.py` |

Local frame used in `config.yaml`: X = east, Y = up, Z = south, metres. Bridge GPS origin: 51.516679763793945, −3.247545003890991, altitude 19.0 m.

## Registration runs

These are the scripts that wrote the current registration files.

| Script | Source | Target | Output |
|---|---|---|---|
| `m1_registration/coarse_align.py` | `Data\02_bridge_manual_aligned.ply` | `Data\cesium_ref.ply` | `outputs\bridge_coarse_global_aligned.ply`, `outputs\coarse_transform_matrix.npy` |
| `m1_registration/icp_refine.py` | `outputs\bridge_coarse_global_aligned.ply` | `Data\cesium_ref.ply` | `outputs\bridge_icp_refined.ply`, `outputs\bridge_icp_refined_roi_0p5.ply`, `outputs\transform_matrix.npy` |
| `m1_registration/run.py` | `Data\02_bridge_manual_aligned.ply` | `data\cesium_ref.ply` | `outputs\transform_matrix.npy`, `outputs\registration_metrics.json` |

## Damage and planning files

| Script | Output |
|---|---|
| `m2_damage/extract_red_corrosion.py` | `Data\semantic_bridge_red_corrosion.ply`, `Data\semantic_bridge_red_corrosion.csv` |
| `m2_damage/cluster_corrosion_Semantic.py` | `outputs\semantic_corrosion_points.csv`, `outputs\semantic_corrosion_regions.csv`, `outputs\semantic_corrosion_clusters.png` |
| `m2_damage/export_geojson_semantic.py` | `outputs\semantic_corrosion_points.geojson`, `outputs\semantic_corrosion_regions.geojson` |
| `m2_damage/run.py` | `outputs\damage_geo.geojson`, `paper_figures\fig2_damage_map.png` |
| `m3_planning/run.py` | `outputs\waypoints_baseline.json`, `outputs\waypoints_weighted.json`, `outputs\waypoints_priority.json`, `outputs\planning_metrics.json`, `outputs\m3_comparison.csv`, `outputs\weight_map.npy`, `paper_figures\fig3_weight_heatmap.png` |

## Source code

### Pipeline runner

Chains M1, M2, M3, and the M4 log summary.

File: `pipeline.py`

```python
from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path


STEPS = [
    ("M1 registration", "m1_registration/run.py"),
    ("M2 damage georeferencing", "m2_damage/run.py"),
    ("M3 path planning", "m3_planning/run.py"),
]


def run_step(name: str, script: str, config: str) -> None:
    print(f"\n=== {name} ===")
    cmd = [sys.executable, script, "--config", config]
    subprocess.run(cmd, check=True)


def main() -> None:
    parser = argparse.ArgumentParser(description="Bridge UAV inspection pipeline runner")
    parser.add_argument("--config", default="config.yaml")
    parser.add_argument("--skip-m4", action="store_true", help="Skip simulation helper step")
    args = parser.parse_args()

    Path("outputs").mkdir(exist_ok=True)
    for name, script in STEPS:
        run_step(name, script, args.config)

    if not args.skip_m4:
        run_step("M4 simulation prep", "m4_simulation/collect_metrics.py", args.config)

    print("\nPipeline completed.")


if __name__ == "__main__":
    main()
```


### Main configuration

Paths, Radyr Footbridge GPS origin, ICP settings, planning settings, and camera settings.

File: `config.yaml`

```yaml
data:
  ply_path: "data/bridge_icp_refined_final_test.ply"
  cesium_ref_mesh: "data/cesium_ref.ply"

  damage_csv: "outputs/semantic_corrosion_points.csv"
  corrosion_clustered_csv: "outputs/semantic_corrosion_points.csv"
  corrosion_regions_csv: "outputs/semantic_corrosion_regions.csv"
  corrosion_points_geojson: "outputs/semantic_corrosion_points.geojson"
  corrosion_regions_geojson: "outputs/semantic_corrosion_regions.geojson"

  damage_geojson: "outputs/damage_geo.geojson"
  output_dir: "outputs"

gps:
  # blosm import origin (scene lat/lon in bridgecutoutpro.blend).
  # Local frame: x = east, y = up, z = south (metres).
  origin_lat: 51.516679763793945
  origin_lon: -3.247545003890991
  origin_alt: 19.0

registration:
  icp_max_distance: 0.5
  icp_max_iterations: 100
  # local_xyz is in the ICP bridge frame: CloudCompare picks on the pre-ICP
  # cropped cloud, moved by outputs/transform_matrix.npy (pre-ICP pick in comment).
  # true_gps picked in Google Earth 3D view (DMS in comments).
  validation_points:
    - name: "South truss end"
      local_xyz: [-11.600909, 78.103578, 29.79234]  # pre-ICP [-12.089590, 78.220894, 30.966747]
      true_gps: [51.516405556, -3.247711111, 19.08]  # 51°30'59.06"N 3°14'51.76"W
    - name: "North truss end"
      local_xyz: [9.510045, 79.608786, -18.219803]  # pre-ICP [8.958334, 79.089973, -17.088779]
      true_gps: [51.516847222, -3.247383333, 19.08]  # 51°31'00.65"N 3°14'50.58"W

planning:
  flight_altitude_normal: 5.0
  flight_altitude_priority: 3.0
  grid_step_normal: 0.5
  grid_step_priority: 0.3
  severity_threshold_high: 0.6
  influence_radius_sigma: 1.5
  drone_speed: 5.0

simulation:
  airsim_origin_lat: 51.516701
  airsim_origin_lon: -3.247509
  airsim_origin_alt: 19.0
  camera_fov_deg: 84
  image_width_px: 1920
  sensor_width_mm: 6.3
  focal_length_mm: 4.5
  runs_per_path: 3
```


### Semantic configuration

Same GPS origin, pointed at the semantic ICP cloud and the red corrosion CSV.

File: `config_semantic.yaml`

```yaml
data:
  ply_path: "Data/semantic_bridge.ply"
  damage_csv: "Data/semantic_bridge_red_corrosion.csv"
  cesium_ref_mesh: "C:/Users/Rhoni/Desktop/trial/Cesium.ply"
  output_dir: "outputs"
  corrosion_clustered_csv: "outputs/semantic_corrosion_points.csv"
  corrosion_regions_csv: "outputs/semantic_corrosion_regions.csv"
  corrosion_points_geojson: "outputs/semantic_corrosion_points.geojson"
  corrosion_regions_geojson: "outputs/semantic_corrosion_regions.geojson"

gps:
  # blosm import origin (scene lat/lon in bridgecutoutpro.blend).
  # Local frame: x = east, y = up, z = south (metres).
  # Desktop/trial/Cesium.ply is in this same blosm frame.
  origin_lat: 51.516679763793945
  origin_lon: -3.247545003890991
  origin_alt: 19.0

registration:
  icp_max_distance: 0.5
  icp_max_iterations: 100
  transform_path: "outputs/transform_matrix_copy(Semantic).npy"
  # true_gps picked in Google Earth 3D view (DMS in comments) - still valid.
  # local_xyz must be re-picked in CloudCompare on Data/semantic_bridge.ply;
  # the config.yaml picks are in the other ICP frame.
  validation_points:
    - name: "South truss end"
      local_xyz: null
      true_gps: [51.516405556, -3.247711111, 19.08]  # 51°30'59.06"N 3°14'51.76"W
    - name: "North truss end"
      local_xyz: null
      true_gps: [51.516847222, -3.247383333, 19.08]  # 51°31'00.65"N 3°14'50.58"W

planning:
  flight_altitude_normal: 5.0
  flight_altitude_priority: 3.0
  grid_step_normal: 0.5
  grid_step_priority: 0.3
  severity_threshold_high: 0.6
  influence_radius_sigma: 1.5
  drone_speed: 5.0

simulation:
  airsim_origin_lat: 51.516701
  airsim_origin_lon: -3.247509
  airsim_origin_alt: 19.0
  camera_fov_deg: 84
  image_width_px: 1920
  sensor_width_mm: 6.3
  focal_length_mm: 4.5
  runs_per_path: 3
```


### M1 coarse alignment

FPFH plus RANSAC. Voxel size 0.25 m. Target mesh is sampled to 200,000 points. Source is `Data\02_bridge_manual_aligned.ply`. Output is `outputs\bridge_coarse_global_aligned.ply`.

File: `m1_registration/coarse_align.py`

```python
from __future__ import annotations

import os
import numpy as np
import open3d as o3d


SOURCE_PATH = r"C:\Users\Rhoni\Documents\bridge-inspection-pipeline\Data\02_bridge_manual_aligned.ply"
TARGET_PATH = r"C:\Users\Rhoni\Documents\bridge-inspection-pipeline\Data\cesium_ref.ply"
OUTPUT_DIR = r"C:\Users\Rhoni\Documents\bridge-inspection-pipeline\outputs"
TRANSFORM_PATH = os.path.join(OUTPUT_DIR, "coarse_transform_matrix.npy")
TRANSFORM_TXT_PATH = os.path.join(OUTPUT_DIR, "coarse_transform_matrix.txt")
ALIGNED_OUTPUT_PATH = os.path.join(OUTPUT_DIR, "bridge_coarse_global_aligned.ply")
REPORT_PATH = os.path.join(OUTPUT_DIR, "coarse_align_report.txt")

TARGET_SAMPLE_POINTS = 200_000
VOXEL_SIZE = 0.25
NORMAL_RADIUS_FACTOR = 2.0
FEATURE_RADIUS_FACTOR = 5.0
RANSAC_DISTANCE_FACTOR = 1.5
EVALUATION_THRESHOLDS = (0.1, 0.5, 0.75, 1.0)


def _load_target_as_dense_cloud(target_path: str) -> o3d.geometry.PointCloud:
    mesh = o3d.io.read_triangle_mesh(target_path)
    if len(mesh.triangles) > 0:
        return mesh.sample_points_uniformly(number_of_points=TARGET_SAMPLE_POINTS)
    return o3d.io.read_point_cloud(target_path)


def _preprocess_cloud(
    cloud: o3d.geometry.PointCloud,
    voxel_size: float,
) -> tuple[o3d.geometry.PointCloud, o3d.pipelines.registration.Feature]:
    down = cloud.voxel_down_sample(voxel_size)
    down.estimate_normals(
        o3d.geometry.KDTreeSearchParamHybrid(
            radius=voxel_size * NORMAL_RADIUS_FACTOR,
            max_nn=30,
        )
    )
    features = o3d.pipelines.registration.compute_fpfh_feature(
        down,
        o3d.geometry.KDTreeSearchParamHybrid(
            radius=voxel_size * FEATURE_RADIUS_FACTOR,
            max_nn=100,
        ),
    )
    return down, features


def estimate_coarse_transform(
    source_path: str = SOURCE_PATH,
    target_path: str = TARGET_PATH,
    voxel_size: float = VOXEL_SIZE,
) -> tuple[np.ndarray, dict, o3d.geometry.PointCloud]:
    print("Loading source cloud:", source_path)
    source = o3d.io.read_point_cloud(source_path)
    print("Loading target mesh/cloud:", target_path)
    target = _load_target_as_dense_cloud(target_path)

    if len(source.points) == 0:
        raise ValueError("Source point cloud is empty or failed to load.")
    if len(target.points) == 0:
        raise ValueError("Target point cloud is empty or failed to load/sample.")

    print("Source points:", len(source.points))
    print("Dense target points:", len(target.points))
    print("Preprocessing for FPFH/RANSAC...")
    source_down, source_features = _preprocess_cloud(source, voxel_size)
    target_down, target_features = _preprocess_cloud(target, voxel_size)
    print("Downsampled source points:", len(source_down.points))
    print("Downsampled target points:", len(target_down.points))

    distance_threshold = voxel_size * RANSAC_DISTANCE_FACTOR
    print("Running RANSAC coarse registration...")
    result = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
        source_down,
        target_down,
        source_features,
        target_features,
        mutual_filter=True,
        max_correspondence_distance=distance_threshold,
        estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPoint(False),
        ransac_n=4,
        checkers=[
            o3d.pipelines.registration.CorrespondenceCheckerBasedOnEdgeLength(0.9),
            o3d.pipelines.registration.CorrespondenceCheckerBasedOnDistance(distance_threshold),
        ],
        criteria=o3d.pipelines.registration.RANSACConvergenceCriteria(100000, 0.999),
    )

    aligned = o3d.geometry.PointCloud(source)
    aligned.transform(result.transformation)

    metrics = {
        "ransac_fitness": float(result.fitness),
        "ransac_rmse": float(result.inlier_rmse),
        "source_points": len(source.points),
        "target_points": len(target.points),
        "source_down_points": len(source_down.points),
        "target_down_points": len(target_down.points),
        "evaluations": {},
    }
    for threshold in EVALUATION_THRESHOLDS:
        evaluation = o3d.pipelines.registration.evaluate_registration(
            aligned,
            target,
            threshold,
            np.eye(4),
        )
        metrics["evaluations"][float(threshold)] = {
            "fitness": float(evaluation.fitness),
            "rmse": float(evaluation.inlier_rmse),
        }

    return np.asarray(result.transformation), metrics, aligned


if __name__ == "__main__":
    print("SCRIPT STARTED")

    if not os.path.exists(SOURCE_PATH):
        raise FileNotFoundError(f"Source file not found: {SOURCE_PATH}")
    if not os.path.exists(TARGET_PATH):
        raise FileNotFoundError(f"Target file not found: {TARGET_PATH}")

    os.makedirs(OUTPUT_DIR, exist_ok=True)

    transform, metrics, aligned_cloud = estimate_coarse_transform()

    np.save(TRANSFORM_PATH, transform)
    np.savetxt(TRANSFORM_TXT_PATH, transform, fmt="%.12g")
    o3d.io.write_point_cloud(ALIGNED_OUTPUT_PATH, aligned_cloud)

    print("\nCoarse alignment finished")
    print("RANSAC fitness:", metrics["ransac_fitness"])
    print("RANSAC RMSE:", metrics["ransac_rmse"])
    print("Evaluation metrics:")
    for threshold, values in metrics["evaluations"].items():
        print(
            f"  threshold {threshold} m: "
            f"fitness={values['fitness']}, rmse={values['rmse']}"
        )
    print("Transformation matrix:")
    print(transform)

    with open(REPORT_PATH, "w", encoding="utf-8") as report:
        report.write(f"Source: {SOURCE_PATH}\n")
        report.write(f"Target: {TARGET_PATH}\n")
        report.write(f"Source points: {metrics['source_points']}\n")
        report.write(f"Dense target points: {metrics['target_points']}\n")
        report.write(f"Downsampled source points: {metrics['source_down_points']}\n")
        report.write(f"Downsampled target points: {metrics['target_down_points']}\n")
        report.write(f"RANSAC fitness: {metrics['ransac_fitness']}\n")
        report.write(f"RANSAC RMSE: {metrics['ransac_rmse']}\n\n")
        report.write("Evaluation metrics:\n")
        for threshold, values in metrics["evaluations"].items():
            report.write(
                f"  threshold {threshold} m: "
                f"fitness={values['fitness']}, rmse={values['rmse']}\n"
            )
        report.write("\nTransformation matrix:\n")
        np.savetxt(report, transform, fmt="%.12g")

    print("Saved transformation matrix to:", TRANSFORM_PATH)
    print("Saved text matrix to:", TRANSFORM_TXT_PATH)
    print("Saved aligned cloud to:", ALIGNED_OUTPUT_PATH)
    print("Saved report to:", REPORT_PATH)
```


### M1 ICP

Staged point-to-plane ICP at 0.5, 0.25, 0.1, and 0.05 m. Voxel size 0.02 m. Full-cloud fitness and RMSE are scored at 0.1, 0.2, 0.5, 0.75, and 1.0 m.

File: `m1_registration/icp_refine.py`

```python
from __future__ import annotations

import os
import numpy as np
import open3d as o3d


SOURCE_PATH = r"C:\Users\Rhoni\Documents\bridge-inspection-pipeline\outputs\bridge_coarse_global_aligned.ply"
TARGET_PATH = r"C:\Users\Rhoni\Documents\bridge-inspection-pipeline\Data\cesium_ref.ply"
OUTPUT_DIR = r"C:\Users\Rhoni\Documents\bridge-inspection-pipeline\outputs"
TRANSFORM_PATH = os.path.join(OUTPUT_DIR, "transform_matrix.npy")
TRANSFORM_TXT_PATH = os.path.join(OUTPUT_DIR, "transform_matrix.txt")
ALIGNED_OUTPUT_PATH = os.path.join(OUTPUT_DIR, "bridge_icp_refined.ply")
ROI_OUTPUT_PATH = os.path.join(OUTPUT_DIR, "bridge_icp_refined_roi_0p5.ply")
REPORT_PATH = os.path.join(OUTPUT_DIR, "icp_refine_report.txt")

VOXEL_SIZE = 0.02
TARGET_SAMPLE_POINTS = 200_000
ICP_STAGES = (0.5, 0.25, 0.1, 0.05)
EVALUATION_THRESHOLDS = (0.1, 0.2, 0.5, 0.75, 1.0)
ROI_KEEP_DISTANCE = 0.5


def run_icp(
    source_path: str,
    target_path: str,
    max_iterations: int = 100,
) -> tuple[np.ndarray, dict, o3d.geometry.PointCloud, o3d.geometry.PointCloud]:
    print("Loading source cloud:", source_path)
    source = o3d.io.read_point_cloud(source_path)

    print("Loading target mesh/cloud:", target_path)
    target_mesh = o3d.io.read_triangle_mesh(target_path)
    if len(target_mesh.triangles) > 0:
        target = target_mesh.sample_points_uniformly(number_of_points=TARGET_SAMPLE_POINTS)
    else:
        target = o3d.io.read_point_cloud(target_path)

    print("Source points:", len(source.points))
    print("Target mesh vertices:", len(target_mesh.vertices))
    print("Target mesh triangles:", len(target_mesh.triangles))
    print("Target points:", len(target.points))

    if len(source.points) == 0:
        raise ValueError("Source point cloud is empty or failed to load.")

    if len(target.points) == 0:
        raise ValueError("Target mesh is empty or failed to sample.")

    print("Downsampling clouds...")
    source_down = source.voxel_down_sample(voxel_size=VOXEL_SIZE)
    target_down = target.voxel_down_sample(voxel_size=VOXEL_SIZE)

    print("Downsampled source points:", len(source_down.points))
    print("Downsampled target points:", len(target_down.points))

    print("Estimating normals...")
    source_down.estimate_normals()
    target_down.estimate_normals()

    print("Running staged point-to-plane ICP...")
    transform = np.eye(4)
    stage_metrics = []
    for distance in ICP_STAGES:
        result = o3d.pipelines.registration.registration_icp(
            source_down,
            target_down,
            max_correspondence_distance=distance,
            init=transform,
            estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            criteria=o3d.pipelines.registration.ICPConvergenceCriteria(
                max_iteration=max_iterations
            ),
        )
        transform = np.asarray(result.transformation)
        stage_metrics.append(
            {
                "threshold": float(distance),
                "fitness": float(result.fitness),
                "rmse": float(result.inlier_rmse),
            }
        )
        print(
            f"Stage {distance} m: fitness={result.fitness}, "
            f"rmse={result.inlier_rmse}"
        )

    full_metrics = {}
    for threshold in EVALUATION_THRESHOLDS:
        evaluation = o3d.pipelines.registration.evaluate_registration(
            source,
            target,
            threshold,
            transform,
        )
        full_metrics[float(threshold)] = {
            "fitness": float(evaluation.fitness),
            "rmse": float(evaluation.inlier_rmse),
        }

    aligned = o3d.geometry.PointCloud(source)
    aligned.transform(transform)

    distances = np.asarray(aligned.compute_point_cloud_distance(target))
    roi_indices = np.flatnonzero(distances <= ROI_KEEP_DISTANCE).tolist()
    roi = aligned.select_by_index(roi_indices)

    roi_metrics = {}
    for threshold in (0.1, 0.5):
        evaluation = o3d.pipelines.registration.evaluate_registration(
            roi,
            target,
            threshold,
            np.eye(4),
        )
        roi_metrics[float(threshold)] = {
            "fitness": float(evaluation.fitness),
            "rmse": float(evaluation.inlier_rmse),
        }

    metrics = {
        "stage": stage_metrics,
        "full": full_metrics,
        "roi": roi_metrics,
        "source_points": len(source.points),
        "roi_points": len(roi.points),
        "target_sample_points": len(target.points),
    }

    return transform, metrics, aligned, roi


if __name__ == "__main__":
    print("SCRIPT STARTED")

    if not os.path.exists(SOURCE_PATH):
        raise FileNotFoundError(f"Source file not found: {SOURCE_PATH}")

    if not os.path.exists(TARGET_PATH):
        raise FileNotFoundError(f"Target file not found: {TARGET_PATH}")

    os.makedirs(OUTPUT_DIR, exist_ok=True)

    T, metrics, aligned, roi = run_icp(
        source_path=SOURCE_PATH,
        target_path=TARGET_PATH,
        max_iterations=100,
    )

    print("\nICP finished")
    print("Full cloud metrics:")
    for threshold, values in metrics["full"].items():
        print(
            f"  threshold {threshold} m: "
            f"fitness={values['fitness']}, rmse={values['rmse']}"
        )
    print("ROI metrics:")
    for threshold, values in metrics["roi"].items():
        print(
            f"  threshold {threshold} m: "
            f"fitness={values['fitness']}, rmse={values['rmse']}"
        )
    print("Transformation matrix:")
    print(T)

    np.save(TRANSFORM_PATH, T)
    np.savetxt(TRANSFORM_TXT_PATH, T, fmt="%.12g")
    o3d.io.write_point_cloud(ALIGNED_OUTPUT_PATH, aligned)
    o3d.io.write_point_cloud(ROI_OUTPUT_PATH, roi)

    with open(REPORT_PATH, "w", encoding="utf-8") as report:
        report.write(f"Source: {SOURCE_PATH}\n")
        report.write(f"Target mesh: {TARGET_PATH}\n")
        report.write(f"Source points: {metrics['source_points']}\n")
        report.write(f"Sampled target points: {metrics['target_sample_points']}\n")
        report.write(
            f"ROI points kept within {ROI_KEEP_DISTANCE} m: "
            f"{metrics['roi_points']}\n\n"
        )
        report.write("ICP stages:\n")
        for stage in metrics["stage"]:
            report.write(
                f"  threshold {stage['threshold']} m: "
                f"fitness={stage['fitness']}, rmse={stage['rmse']}\n"
            )
        report.write("\nFull cloud metrics:\n")
        for threshold, values in metrics["full"].items():
            report.write(
                f"  threshold {threshold} m: "
                f"fitness={values['fitness']}, rmse={values['rmse']}\n"
            )
        report.write("\nROI metrics:\n")
        for threshold, values in metrics["roi"].items():
            report.write(
                f"  threshold {threshold} m: "
                f"fitness={values['fitness']}, rmse={values['rmse']}\n"
            )

    print("Saved transformation matrix to:", TRANSFORM_PATH)
    print("Saved text matrix to:", TRANSFORM_TXT_PATH)
    print("Saved aligned full cloud to:", ALIGNED_OUTPUT_PATH)
    print("Saved ROI cloud to:", ROI_OUTPUT_PATH)
    print("Saved report to:", REPORT_PATH)

```


### M1 module runner

Calls coarse alignment, then ICP, and saves `outputs/transform_matrix.npy`.

File: `m1_registration/run.py`

```python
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
```


### M1 validation helper

Mean of a list of check-point errors in metres.

File: `m1_registration/validate.py`

```python

from __future__ import annotations

import math

import numpy as np

# Final alignment checkpoint coordinates
# All coordinates are in metres, in the same reference frame.

checkpoints = {
    "Checkpoint 1 - First bridge end": {
        "3DGS": [-13.039976, 78.061562, 26.681152],
        "Cesium": [-10.538328, 77.965775, 27.364361],
    },
    "Checkpoint 2 - Opposite bridge end": {
        "3DGS": [11.442516, 78.964355, -20.704086],
        "Cesium": [13.909409, 78.937218, -20.132351],
    },
    "Checkpoint 3 - Midspan truss connection": {
        "3DGS": [-0.076781, 81.826912, 5.314130],
        "Cesium": [0.619047, 81.443146, 5.610061],
    },
}


def mean_error_m(errors_m: list[float]) -> float:
    if not errors_m:
        return math.nan
    return sum(errors_m) / len(errors_m)


def rmse_m(errors_m: list[float]) -> float:
    if not errors_m:
        return math.nan
    return math.sqrt(sum(e**2 for e in errors_m) / len(errors_m))


def validate_checkpoints():
    errors = []

    for name, points in checkpoints.items():
        source = np.array(points["3DGS"], dtype=float)
        reference = np.array(points["Cesium"], dtype=float)

        difference = source - reference
        distance = float(np.linalg.norm(difference))

        errors.append(distance)

        print(f"\n{name}")
        print(f"Delta X: {difference[0]:.6f} m")
        print(f"Delta Y: {difference[1]:.6f} m")
        print(f"Delta Z: {difference[2]:.6f} m")
        print(f"Positional error: {distance:.6f} m")

    print("\n--- Overall validation ---")
    print(f"Mean error: {mean_error_m(errors):.6f} m")
    print(f"Checkpoint RMSE: {rmse_m(errors):.6f} m")


if __name__ == "__main__":
    validate_checkpoints()
```


The earlier single-pass and mesh-sampled ICP trial scripts are not in the project. The current registration files were written by `m1_registration/coarse_align.py`, `m1_registration/icp_refine.py`, and `m1_registration/run.py`.


### M2 damage georeferencing

Writes `outputs/damage_geo.geojson` from `outputs/semantic_corrosion_points.csv`. Latitude and longitude use the blosm frame (X east, Z south). Severity is the cluster size divided by the largest cluster.

File: `m2_damage/run.py`

```python
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import geopandas as gpd
import pandas as pd
import yaml
from shapely.geometry import Point

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from m2_damage.export_geojson_semantic import local_to_gps  # noqa: E402
from m2_damage.visualise import save_severity_plot  # noqa: E402


def _resolve(root: Path, path_value: str) -> Path:
    path = Path(path_value)
    if path.is_absolute():
        return path
    return root / path


def _severity(df: pd.DataFrame) -> pd.Series:
    if "severity" in df.columns:
        return df["severity"].astype(float)
    if "cluster_id" not in df.columns:
        return pd.Series(1.0, index=df.index)
    real = df["cluster_id"] >= 0
    sizes = df.loc[real].groupby("cluster_id").size()
    max_size = float(sizes.max()) if len(sizes) else 1.0
    return df["cluster_id"].map(sizes).fillna(1.0) / max_size


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="config.yaml")
    args = parser.parse_args()

    config_path = Path(args.config).resolve()
    cfg = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    root = config_path.parent
    out_dir = _resolve(root, cfg["data"]["output_dir"])
    out_dir.mkdir(parents=True, exist_ok=True)

    df = pd.read_csv(_resolve(root, cfg["data"]["damage_csv"]))
    origin_lat = float(cfg["gps"]["origin_lat"])
    origin_lon = float(cfg["gps"]["origin_lon"])
    origin_alt = float(cfg["gps"]["origin_alt"])

    x_name = "x_local" if "x_local" in df.columns else "x"
    y_name = "y_local" if "y_local" in df.columns else "y"
    z_name = "z_local" if "z_local" in df.columns else "z"
    severity = _severity(df)

    rows = []
    for index, record in df.iterrows():
        lat, lon = local_to_gps(float(record[x_name]), float(record[z_name]), origin_lat, origin_lon)
        rows.append(
            {
                "id": int(record.id),
                "lat": float(lat),
                "lon": float(lon),
                "alt": origin_alt,
                "local_y": float(record[y_name]),
                "severity": float(severity.loc[index]),
                "defect_type": str(record.defect_type),
                "cluster_id": int(record.cluster_id) if "cluster_id" in df.columns else -1,
                "geometry": Point(float(lon), float(lat)),
            }
        )

    gdf = gpd.GeoDataFrame(rows, crs="EPSG:4326")
    geojson = _resolve(root, cfg["data"].get("damage_geojson", str(out_dir / "damage_geo.geojson")))
    geojson.parent.mkdir(parents=True, exist_ok=True)
    gdf.to_file(geojson, driver="GeoJSON")
    save_severity_plot(str(geojson), str(root / "paper_figures" / "fig2_damage_map.png"))
    print(f"Exported {len(gdf)} points to {geojson}")
    print(f"Severity range: {gdf.severity.min():.4f} to {gdf.severity.max():.4f}")


if __name__ == "__main__":
    main()
```


### M2 severity plot

Saves the severity map at 300 dpi.

File: `m2_damage/visualise.py`

```python
from __future__ import annotations

from pathlib import Path

import geopandas as gpd
import matplotlib.pyplot as plt


def save_severity_plot(geojson_path: str, output_png: str) -> None:
    gdf = gpd.read_file(geojson_path)
    ax = gdf.plot(column="severity", legend=True, figsize=(8, 6), cmap="inferno")
    ax.set_title("Damage Severity Map")
    plt.tight_layout()
    Path(output_png).parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(output_png, dpi=300)
```


### M2 red corrosion extraction

Keeps a point when red exceeds both green and blue by 40. Run on `Data/semantic_bridge.ply`, this writes `Data/semantic_bridge_red_corrosion.ply` and `Data/semantic_bridge_red_corrosion.csv`.

File: `m2_damage/extract_red_corrosion.py`

```python
from __future__ import annotations

import argparse
import csv
from pathlib import Path

import numpy as np

# A point is kept when red exceeds both green and blue by this many levels.
# Thresholds from 20 to 60 selected the same dark-red points, about RGB (130, 40, 38).
DEFAULT_MARGIN = 40

PLY_TYPES = {
    "char": "i1",
    "int8": "i1",
    "uchar": "u1",
    "uint8": "u1",
    "short": "<i2",
    "int16": "<i2",
    "ushort": "<u2",
    "uint16": "<u2",
    "int": "<i4",
    "int32": "<i4",
    "uint": "<u4",
    "uint32": "<u4",
    "float": "<f4",
    "float32": "<f4",
    "double": "<f8",
    "float64": "<f8",
}

RED_NAMES = ("red", "r")
GREEN_NAMES = ("green", "g")
BLUE_NAMES = ("blue", "b")
INDEX_NAMES = ("idx", "original_cloud_index", "cloud_index", "scalar_cloud_index")


def _header_end(raw: bytes) -> int:
    marker = b"end_header"
    start = raw.find(marker)
    if start < 0:
        raise ValueError("PLY header has no end_header line.")
    line_end = raw.find(b"\n", start)
    if line_end < 0:
        raise ValueError("PLY header is truncated.")
    return line_end + 1


def _vertex_dtype(header: str) -> tuple[np.dtype, int]:
    if "format binary_little_endian" not in header:
        raise ValueError("Only binary little-endian PLY files are supported.")

    in_vertex = False
    count = None
    fields: list[tuple[str, str]] = []
    for line in header.splitlines():
        parts = line.split()
        if not parts:
            continue
        if parts[0] == "element":
            if in_vertex:
                break
            in_vertex = parts[1] == "vertex"
            if in_vertex:
                count = int(parts[2])
            continue
        if in_vertex and parts[0] == "property":
            if parts[1] == "list":
                raise ValueError("List properties on vertices are not supported.")
            ply_type = parts[1]
            name = parts[2]
            if ply_type not in PLY_TYPES:
                raise ValueError(f"Unsupported PLY property type: {ply_type}")
            fields.append((name, PLY_TYPES[ply_type]))

    if count is None or not fields:
        raise ValueError("PLY header has no vertex properties.")
    return np.dtype(fields), count


def _colour_name(names: tuple[str, ...], fields: list[str]) -> str:
    for name in names:
        if name in fields:
            return name
    raise ValueError(f"PLY vertices have no colour field named {names}.")


def extract_red_points(path: Path, margin: int = DEFAULT_MARGIN) -> tuple[np.ndarray, str]:
    raw = path.read_bytes()
    header_end = _header_end(raw)
    header = raw[:header_end].decode("ascii")
    dtype, count = _vertex_dtype(header)
    vertices = np.frombuffer(raw, dtype=dtype, offset=header_end, count=count)
    if len(vertices) != count:
        raise ValueError(f"Expected {count} vertices, read {len(vertices)}.")

    fields = list(dtype.names or ())
    red_name = _colour_name(RED_NAMES, fields)
    green_name = _colour_name(GREEN_NAMES, fields)
    blue_name = _colour_name(BLUE_NAMES, fields)
    red = vertices[red_name].astype(np.int16)
    green = vertices[green_name].astype(np.int16)
    blue = vertices[blue_name].astype(np.int16)
    selected = vertices[(red - green > margin) & (red - blue > margin)]

    new_header = header.replace(
        f"element vertex {count}",
        f"element vertex {len(selected)}",
        1,
    )
    return selected, new_header


def write_outputs(source: Path, selected: np.ndarray, header: str) -> tuple[Path, Path]:
    ply_path = source.with_name(f"{source.stem}_red_corrosion.ply")
    csv_path = source.with_name(f"{source.stem}_red_corrosion.csv")
    ply_path.write_bytes(header.encode("ascii") + selected.tobytes())

    fields = list(selected.dtype.names or ())
    index_name = next((name for name in INDEX_NAMES if name in fields), None)
    red_name = _colour_name(RED_NAMES, fields)
    green_name = _colour_name(GREEN_NAMES, fields)
    blue_name = _colour_name(BLUE_NAMES, fields)

    columns = ["id"]
    if index_name is not None:
        columns.append("original_cloud_index")
    columns.extend(["x", "y", "z", "red", "green", "blue", "defect_type"])

    with csv_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(columns)
        for number, point in enumerate(selected, start=1):
            row = [number]
            if index_name is not None:
                row.append(int(point[index_name]))
            row.extend(
                [
                    float(point["x"]),
                    float(point["y"]),
                    float(point["z"]),
                    int(point[red_name]),
                    int(point[green_name]),
                    int(point[blue_name]),
                    "corrosion",
                ]
            )
            writer.writerow(row)

    return ply_path, csv_path


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Extract dark-red points from a semantic bridge PLY as potential corrosion."
    )
    parser.add_argument(
        "--input",
        required=True,
        help="Binary little-endian PLY with RGB colours.",
    )
    parser.add_argument(
        "--margin",
        type=int,
        default=DEFAULT_MARGIN,
        help="Minimum amount by which red must exceed green and blue.",
    )
    args = parser.parse_args()

    source = Path(args.input)
    if not source.exists():
        raise FileNotFoundError(source)

    selected, header = extract_red_points(source, margin=args.margin)
    ply_path, csv_path = write_outputs(source, selected, header)

    print(f"Source: {source}")
    print(f"Red margin: {args.margin}")
    print(f"Red points: {len(selected)}")
    print(f"Saved PLY: {ply_path}")
    print(f"Saved CSV: {csv_path}")


if __name__ == "__main__":
    main()
```


### M2 corrosion clustering

DBSCAN on red corrosion points. Default eps 0.20, min samples 5. This non-semantic script was not used for the current semantic outputs.

File: `m2_damage/cluster_corrosion.py`

```python

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from sklearn.cluster import DBSCAN


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Cluster red corrosion points into 3D regions."
    )
    parser.add_argument(
        "--input",
        default="data/semantic_bridge_merged_Cesium - Cloud v2 - RED corrosion points.csv",
        help="Path to the Cesium-aligned red corrosion CSV",
    )
    parser.add_argument(
        "--output",
        default="outputs",
        help="Directory for clustering results",
    )
    parser.add_argument(
        "--eps",
        type=float,
        default=0.20,
        help="DBSCAN neighbourhood radius in model units",
    )
    parser.add_argument(
        "--min-samples",
        type=int,
        default=5,
        help="Minimum number of neighbouring points",
    )
    args = parser.parse_args()

    # Create output directory
    output_dir = Path(args.output)
    output_dir.mkdir(parents=True, exist_ok=True)

    # Load corrosion points
    input_path = Path(args.input)

    if not input_path.exists():
        raise FileNotFoundError(
            f"Cannot find CSV: {input_path.resolve()}"
        )

    df = pd.read_csv(input_path)

    required_columns = {"x", "y", "z"}
    missing = required_columns - set(df.columns)

    if missing:
        raise ValueError(
            f"Missing coordinate columns: {sorted(missing)}"
        )

    xyz = df[["x", "y", "z"]].to_numpy(dtype=float)

    if len(xyz) == 0:
        raise ValueError("The corrosion CSV is empty.")

    if not np.isfinite(xyz).all():
        raise ValueError("Coordinates contain NaN or infinite values.")

    # DBSCAN clustering in 3D
    model = DBSCAN(
        eps=args.eps,
        min_samples=args.min_samples,
        metric="euclidean",
    )

    df["cluster_id"] = model.fit_predict(xyz)

    # Save all points with their assigned cluster
    points_path = output_dir / "corrosion_points_clustered.csv"
    df.to_csv(points_path, index=False)

    # Calculate region statistics
    regions = []

    for cluster_id, group in df[df["cluster_id"] >= 0].groupby(
        "cluster_id"
    ):
        centre = group[["x", "y", "z"]].mean()

        extents = (
            group[["x", "y", "z"]].max()
            - group[["x", "y", "z"]].min()
        )

        regions.append({
            "cluster_id": int(cluster_id),
            "number_of_points": len(group),
            "centre_x": float(centre["x"]),
            "centre_y": float(centre["y"]),
            "centre_z": float(centre["z"]),
            "x_extent": float(extents["x"]),
            "y_extent": float(extents["y"]),
            "z_extent": float(extents["z"]),
            "max_extent": float(extents.max()),
        })

    columns = [
        "cluster_id",
        "number_of_points",
        "centre_x",
        "centre_y",
        "centre_z",
        "x_extent",
        "y_extent",
        "z_extent",
        "max_extent",
    ]

    regions_df = pd.DataFrame(regions, columns=columns)

    if not regions_df.empty:
        regions_df = regions_df.sort_values(
            "number_of_points",
            ascending=False,
        )

    regions_path = output_dir / "corrosion_regions.csv"
    regions_df.to_csv(regions_path, index=False)

    # Print results
    n_clusters = df.loc[
        df["cluster_id"] >= 0, "cluster_id"
    ].nunique()

    n_noise = int((df["cluster_id"] == -1).sum())

    print("\n--- CORROSION CLUSTERING RESULTS ---")
    print(f"Total corrosion points: {len(df)}")
    print(f"Number of corrosion regions: {n_clusters}")
    print(f"Noise points: {n_noise}")
    print(f"DBSCAN eps: {args.eps}")
    print(f"DBSCAN min_samples: {args.min_samples}")

    print("\nLargest corrosion regions:")
    print(regions_df.head(10).to_string(index=False))

    # 3D visualisation
    fig = plt.figure(figsize=(12, 8))
    ax = fig.add_subplot(111, projection="3d")

    cluster_ids = df["cluster_id"].to_numpy()
    valid = cluster_ids >= 0

    if valid.any():
        ax.scatter(
            xyz[valid, 0],
            xyz[valid, 1],
            xyz[valid, 2],
            c=cluster_ids[valid],
            cmap="tab20",
            s=8,
            alpha=0.85,
        )

    if (~valid).any():
        ax.scatter(
            xyz[~valid, 0],
            xyz[~valid, 1],
            xyz[~valid, 2],
            c="grey",
            s=5,
            alpha=0.4,
            label="Noise",
        )

    ax.set_xlabel("Cesium X")
    ax.set_ylabel("Cesium Y")
    ax.set_zlabel("Cesium Z")
    ax.set_title(
        f"Corrosion regions: {n_clusters} clusters, {n_noise} noise points"
    )

    if (~valid).any():
        ax.legend()

    ax.set_box_aspect(np.ptp(xyz, axis=0) + 1e-6)

    figure_path = output_dir / "corrosion_clusters_3d.png"

    plt.tight_layout()
    plt.savefig(figure_path, dpi=300)
    plt.close(fig)

    print("\nFiles saved:")
    print(points_path)
    print(regions_path)
    print(figure_path)


if __name__ == "__main__":
    main()
```


### M2 semantic corrosion clustering

Same clustering. Input is `Data/semantic_bridge_red_corrosion.csv`. Outputs are `outputs/semantic_corrosion_points.csv`, `outputs/semantic_corrosion_regions.csv`, and `outputs/semantic_corrosion_clusters.png`.

File: `m2_damage/cluster_corrosion_Semantic.py`

```python

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from sklearn.cluster import DBSCAN


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Cluster red corrosion points into 3D regions."
    )
    parser.add_argument(
    "--input",
    default=r"C:\Users\Rhoni\Documents\bridge-inspection-pipeline\Data\semantic_bridge_red_corrosion.csv",
    help="Path to the final ICP-aligned corrosion CSV",

    )
    parser.add_argument(
        "--output",
        default="outputs",
        help="Directory for clustering results",
    )
    parser.add_argument(
        "--eps",
        type=float,
        default=0.20,
        help="DBSCAN neighbourhood radius in model units",
    )
    parser.add_argument(
        "--min-samples",
        type=int,
        default=5,
        help="Minimum number of neighbouring points",
    )
    args = parser.parse_args()

    # Create output directory
    output_dir = Path(args.output)
    output_dir.mkdir(parents=True, exist_ok=True)

    # Load corrosion points
    input_path = Path(args.input)

    if not input_path.exists():
        raise FileNotFoundError(
            f"Cannot find CSV: {input_path.resolve()}"
        )

    df = pd.read_csv(input_path)

    required_columns = {"x", "y", "z"}
    missing = required_columns - set(df.columns)

    if missing:
        raise ValueError(
            f"Missing coordinate columns: {sorted(missing)}"
        )

    xyz = df[["x", "y", "z"]].to_numpy(dtype=float)

    if len(xyz) == 0:
        raise ValueError("The corrosion CSV is empty.")

    if not np.isfinite(xyz).all():
        raise ValueError("Coordinates contain NaN or infinite values.")

    # DBSCAN clustering in 3D
    model = DBSCAN(
        eps=args.eps,
        min_samples=args.min_samples,
        metric="euclidean",
    )

    df["cluster_id"] = model.fit_predict(xyz)

    # Save all points with their assigned cluster
    points_path = output_dir / "semantic_corrosion_points.csv"
    df.to_csv(points_path, index=False)

    # Calculate region statistics
    regions = []

    for cluster_id, group in df[df["cluster_id"] >= 0].groupby(
        "cluster_id"
    ):
        centre = group[["x", "y", "z"]].mean()

        extents = (
            group[["x", "y", "z"]].max()
            - group[["x", "y", "z"]].min()
        )

        regions.append({
            "cluster_id": int(cluster_id),
            "number_of_points": len(group),
            "centre_x": float(centre["x"]),
            "centre_y": float(centre["y"]),
            "centre_z": float(centre["z"]),
            "x_extent": float(extents["x"]),
            "y_extent": float(extents["y"]),
            "z_extent": float(extents["z"]),
            "max_extent": float(extents.max()),
        })

    columns = [
        "cluster_id",
        "number_of_points",
        "centre_x",
        "centre_y",
        "centre_z",
        "x_extent",
        "y_extent",
        "z_extent",
        "max_extent",
    ]

    regions_df = pd.DataFrame(regions, columns=columns)

    if not regions_df.empty:
        regions_df = regions_df.sort_values(
            "number_of_points",
            ascending=False,
        )

    regions_path = output_dir / "semantic_corrosion_regions.csv"
    regions_df.to_csv(regions_path, index=False)

    # Print results
    n_clusters = df.loc[
        df["cluster_id"] >= 0, "cluster_id"
    ].nunique()

    n_noise = int((df["cluster_id"] == -1).sum())

    print("\n--- CORROSION CLUSTERING RESULTS ---")
    print(f"Total corrosion points: {len(df)}")
    print(f"Number of corrosion regions: {n_clusters}")
    print(f"Noise points: {n_noise}")
    print(f"DBSCAN eps: {args.eps}")
    print(f"DBSCAN min_samples: {args.min_samples}")

    print("\nLargest corrosion regions:")
    print(regions_df.head(10).to_string(index=False))

    # 3D visualisation
    fig = plt.figure(figsize=(12, 8))
    ax = fig.add_subplot(111, projection="3d")

    cluster_ids = df["cluster_id"].to_numpy()
    valid = cluster_ids >= 0

    if valid.any():
        ax.scatter(
            xyz[valid, 0],
            xyz[valid, 1],
            xyz[valid, 2],
            c=cluster_ids[valid],
            cmap="tab20",
            s=8,
            alpha=0.85,
        )

    if (~valid).any():
        ax.scatter(
            xyz[~valid, 0],
            xyz[~valid, 1],
            xyz[~valid, 2],
            c="grey",
            s=5,
            alpha=0.4,
            label="Noise",
        )

    ax.set_xlabel("Cesium X")
    ax.set_ylabel("Cesium Y")
    ax.set_zlabel("Cesium Z")
    ax.set_title(
        f"Corrosion regions: {n_clusters} clusters, {n_noise} noise points"
    )

    if (~valid).any():
        ax.legend()

    ax.set_box_aspect(np.ptp(xyz, axis=0) + 1e-6)

    figure_path = output_dir / "semantic_corrosion_clusters.png"

    plt.tight_layout()
    plt.savefig(figure_path, dpi=300)
    plt.close(fig)

    print("\nFiles saved:")
    print(points_path)
    print(regions_path)
    print(figure_path)


if __name__ == "__main__":
    main()
```


### M2 semantic GeoJSON export

Converts the blosm local frame to latitude and longitude. X is east and Z is south, so north is −Z.

File: `m2_damage/export_geojson_semantic.py`

```python
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import pandas as pd
import yaml

EARTH_RADIUS_M = 6378137.0


def local_to_gps(x, z, origin_lat, origin_lon):
    # blosm local frame: x = east, z = south, so north = -z
    east = x
    north = -z
    lat = origin_lat + math.degrees(north / EARTH_RADIUS_M)
    lon = origin_lon + math.degrees(
        east / (EARTH_RADIUS_M * math.cos(math.radians(origin_lat)))
    )
    return lat, lon


def write_geojson(features, name, path):
    collection = {
        "type": "FeatureCollection",
        "name": name,
        "crs": {
            "type": "name",
            "properties": {"name": "urn:ogc:def:crs:OGC:1.3:CRS84"},
        },
        "features": features,
    }
    with open(path, "w", encoding="utf-8") as f:
        json.dump(collection, f, indent=1)


def point_feature(lat, lon, properties):
    return {
        "type": "Feature",
        "properties": properties,
        "geometry": {"type": "Point", "coordinates": [lon, lat]},
    }


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Export semantic corrosion points and regions to GeoJSON for QGIS."
    )
    parser.add_argument("--config", default="config_semantic.yaml")
    args = parser.parse_args()

    with open(args.config, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    origin_lat = cfg["gps"]["origin_lat"]
    origin_lon = cfg["gps"]["origin_lon"]
    data = cfg["data"]

    points = pd.read_csv(data["corrosion_clustered_csv"])
    regions = pd.read_csv(data["corrosion_regions_csv"])

    point_features = []
    for row in points.itertuples(index=False):
        lat, lon = local_to_gps(row.x, row.z, origin_lat, origin_lon)
        point_features.append(point_feature(lat, lon, {
            "id": int(row.id),
            "cluster_id": int(row.cluster_id),
            "defect_type": row.defect_type,
            "lat": lat,
            "lon": lon,
            "local_x": float(row.x),
            "local_y": float(row.y),
            "local_z": float(row.z),
            "red": int(row.red),
            "green": int(row.green),
            "blue": int(row.blue),
        }))

    region_features = []
    for row in regions.itertuples(index=False):
        lat, lon = local_to_gps(row.centre_x, row.centre_z, origin_lat, origin_lon)
        region_features.append(point_feature(lat, lon, {
            "cluster_id": int(row.cluster_id),
            "defect_type": "corrosion",
            "number_of_points": int(row.number_of_points),
            "lat": lat,
            "lon": lon,
            "centre_x": float(row.centre_x),
            "centre_y": float(row.centre_y),
            "centre_z": float(row.centre_z),
            "x_extent": float(row.x_extent),
            "y_extent": float(row.y_extent),
            "z_extent": float(row.z_extent),
            "max_extent": float(row.max_extent),
        }))

    points_path = Path(data["corrosion_points_geojson"])
    regions_path = Path(data["corrosion_regions_geojson"])
    points_path.parent.mkdir(parents=True, exist_ok=True)

    write_geojson(point_features, "semantic_corrosion_points", points_path)
    write_geojson(region_features, "semantic_corrosion_regions", regions_path)

    lats = [f["geometry"]["coordinates"][1] for f in point_features]
    lons = [f["geometry"]["coordinates"][0] for f in point_features]

    print("\n--- SEMANTIC GEOJSON EXPORT ---")
    print(f"Config: {args.config}")
    print(f"GPS origin: {origin_lat}, {origin_lon}")
    print(f"Corrosion points: {len(point_features)}")
    print(f"Corrosion regions: {len(region_features)}")
    print(f"Latitude range: {min(lats):.7f} to {max(lats):.7f}")
    print(f"Longitude range: {min(lons):.7f} to {max(lons):.7f}")
    print("\nFiles saved:")
    print(points_path)
    print(regions_path)


if __name__ == "__main__":
    main()
```


### M3 deck grid

0.5 m cells on a deck 54.11 m by 2.467244 m, plus the lawnmower waypoint helper.

File: `m3_planning/grid_baseline.py`

```python
from __future__ import annotations
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
# Bridge measurements (metres)
BRIDGE_LENGTH_M = 54.11
DECK_WIDTH_M = 2.467244
GRID_STEP_M = 0.5
def cell_edges(extent_m: float, step_m: float) -> np.ndarray:
    n_cells = int(np.ceil(extent_m / step_m))
    edges = np.arange(n_cells + 1) * step_m
    edges[-1] = extent_m
    return edges
def build_grid(x_edges: np.ndarray, y_edges: np.ndarray) -> np.ndarray:
    x_centres = (x_edges[:-1] + x_edges[1:]) / 2
    y_centres = (y_edges[:-1] + y_edges[1:]) / 2
    x_sizes = np.diff(x_edges)
    y_sizes = np.diff(y_edges)
    xc, yc = np.meshgrid(x_centres, y_centres, indexing="ij")
    dx, dy = np.meshgrid(x_sizes, y_sizes, indexing="ij")
    return np.stack([xc, yc, dx, dy], axis=-1)
def plot_grid(grid: np.ndarray, path: str) -> None:
    fig, (ax_full, ax_end) = plt.subplots(2, 1, figsize=(14, 5))
    for ax in (ax_full, ax_end):
        for xc, yc, dx, dy in grid.reshape(-1, 4):
            partial = dx < GRID_STEP_M or dy < GRID_STEP_M
            ax.add_patch(Rectangle((xc - dx / 2, yc - dy / 2), dx, dy,
                                   facecolor="orange" if partial else "lightsteelblue",
                                   edgecolor="black", linewidth=0.4))
        ax.set_aspect("equal")
        ax.set_ylim(0, DECK_WIDTH_M)
        ax.set_ylabel("Across deck (m)")
    ax_full.set_xlim(0, BRIDGE_LENGTH_M)
    ax_full.set_title(f"Bridge deck grid: {grid.shape[0]} x {grid.shape[1]} cells "
                      f"at {GRID_STEP_M} m (orange = partial cells)")
    ax_end.set_xlim(BRIDGE_LENGTH_M - 3, BRIDGE_LENGTH_M)
    ax_end.set_title("Close-up of the last 3 m")
    ax_end.set_xlabel("Along bridge (m)")
    fig.tight_layout()
    fig.savefig(path, dpi=300)
    plt.close(fig)
def lawnmower(points: list[tuple[float, float]],
              alt: float, speed: float) -> list[dict]:
    waypoints = []
    for i, (lat, lon) in enumerate(points):
        waypoints.append({
            "lat": lat,
            "lon": lon,
            "alt": alt,
            "speed": speed,
            "wp_id": i
        })
    return waypoints
if __name__ == "__main__":
    x_edges = cell_edges(BRIDGE_LENGTH_M, GRID_STEP_M)
    y_edges = cell_edges(DECK_WIDTH_M, GRID_STEP_M)
    print("Along-bridge cells:", len(x_edges) - 1)
    print("Across-deck cells:", len(y_edges) - 1)
    print("Total grid cells:",
          (len(x_edges) - 1) * (len(y_edges) - 1))
    print("Last cell length:",
          round(x_edges[-1] - x_edges[-2], 4), "m")
    print("Last cell width:",
          round(y_edges[-1] - y_edges[-2], 6), "m")
    grid = build_grid(x_edges, y_edges)
    print("Grid array shape:", grid.shape)
    print("First cell [x, y, length, width]:", grid[0, 0])
    print("Last cell  [x, y, length, width]:", grid[-1, -1])
    deck_area = (grid[..., 2] * grid[..., 3]).sum()
    print("Deck area from cells:", round(float(deck_area), 4), "m²",
          "| expected:", round(BRIDGE_LENGTH_M * DECK_WIDTH_M, 4), "m²")
    np.save("outputs/bridge_grid.npy", grid)
    print("Saved outputs/bridge_grid.npy")
    is_partial = (grid[..., 2] < GRID_STEP_M) | (grid[..., 3] < GRID_STEP_M)
    print("Partial cells:", int(is_partial.sum()), "| full cells:", int((~is_partial).sum()))
    plot_grid(grid, "outputs/bridge_grid.png")
    print("Saved outputs/bridge_grid.png")
```


### M3 weight map

Gaussian severity kernel. Distance is converted from degrees with 111320 m per degree.

File: `m3_planning/weight_map.py`

```python
from __future__ import annotations

import numpy as np


def build_weight_map(grid_lat: np.ndarray, grid_lon: np.ndarray, damage_df, sigma: float = 1.5) -> np.ndarray:
    W = np.zeros((len(grid_lat), len(grid_lon)))
    for _, dmg in damage_df.iterrows():
        dlat = grid_lat[:, None] - dmg.lat
        dlon = grid_lon[None, :] - dmg.lon
        dist = np.sqrt((dlat * 111320) ** 2 + (dlon * 111320 * np.cos(np.radians(dmg.lat))) ** 2)
        W += dmg.severity * np.exp(-(dist**2) / (2 * sigma**2))
    return W / (W.max() + 1e-9)
```


### M3 weighted planner

Lawnmower path. Cells above the severity threshold are flown at the priority altitude, with a 0.3 m extra sample.

File: `m3_planning/weighted_planner.py`

```python
from __future__ import annotations

import numpy as np


def plan_weighted(
    grid_lat: np.ndarray,
    grid_lon: np.ndarray,
    W: np.ndarray,
    threshold: float,
    alt_normal: float,
    alt_priority: float,
    speed: float,
) -> list[dict]:

    waypoints = []

    # Convert distances between degrees and metres
    mean_lat = float(np.mean(grid_lat))
    metres_per_lat = 111320.0
    metres_per_lon = 111320.0 * np.cos(np.radians(mean_lat))

    # High-priority zones receive additional inspection points
    for i, lat in enumerate(grid_lat):

        columns = (
            range(len(grid_lon))
            if i % 2 == 0
            else range(len(grid_lon) - 1, -1, -1)
        )

        for j in columns:
            lon = grid_lon[j]
            high_priority = W[i, j] > threshold

            altitude = (
                alt_priority if high_priority else alt_normal
            )

            waypoints.append({
                "lat": float(lat),
                "lon": float(lon),
                "alt": float(altitude),
                "speed": float(speed),
                "wp_id": len(waypoints)
            })

            if high_priority:
                # Add a nearby point 0.3 m along the
                # longitudinal direction for denser sampling
                direction = 1 if i % 2 == 0 else -1
                offset_lon = (
                    direction * 0.3 / metres_per_lon
                )

                waypoints.append({
                    "lat": float(lat),
                    "lon": float(lon + offset_lon),
                    "alt": float(alt_priority),
                    "speed": float(speed),
                    "wp_id": len(waypoints)
                })

    return waypoints
```


### M3 priority-only planner

Keeps cells whose weight is above the threshold.

File: `m3_planning/priority_planner.py`

```python
from __future__ import annotations

import numpy as np


def plan_priority_only(grid_lat: np.ndarray, grid_lon: np.ndarray, W: np.ndarray, threshold: float, alt: float, speed: float) -> list[dict]:
    waypoints = []
    wp_id = 0
    for i, lat in enumerate(grid_lat):
        for j, lon in enumerate(grid_lon):
            if W[i, j] <= threshold:
                continue
            waypoints.append({"lat": float(lat), "lon": float(lon), "alt": float(alt), "speed": float(speed), "wp_id": wp_id})
            wp_id += 1
    return waypoints
```


### M3 metrics

Path length, flight time, high-priority coverage, weighted score, and theoretical GSD.

File: `m3_planning/evaluate.py`

```python
from __future__ import annotations

import math
import numpy as np


def path_length_m(waypoints: list[dict]) -> float:
    """Calculate 3D waypoint path length in metres."""
    if len(waypoints) < 2:
        return 0.0

    total = 0.0

    for a, b in zip(waypoints[:-1], waypoints[1:]):
        mean_lat = math.radians(
            (a["lat"] + b["lat"]) / 2
        )

        north = (b["lat"] - a["lat"]) * 111320
        east = (
            (b["lon"] - a["lon"])
            * 111320
            * math.cos(mean_lat)
        )
        vertical = b["alt"] - a["alt"]

        total += math.sqrt(
            north**2 + east**2 + vertical**2
        )

    return total


def flight_time_min(waypoints: list[dict],
                    speed: float = 5.0) -> float:
    """Ideal flight time at constant speed."""
    return path_length_m(waypoints) / speed / 60


def gsd_cm_per_pixel(
    altitude_m: float,
    sensor_width_mm: float = 6.3,
    focal_length_mm: float = 4.5,
    image_width_px: int = 1920,
) -> float:
    """Theoretical nadir GSD for a flat surface."""
    return (
        altitude_m
        * sensor_width_mm
        / (focal_length_mm * image_width_px)
        * 100
    )


def high_priority_coverage(
    waypoints: list[dict],
    grid_lat: np.ndarray,
    grid_lon: np.ndarray,
    W: np.ndarray,
    threshold: float = 0.6,
    tolerance_m: float = 0.25,
) -> float:
    """
    Percentage of high-priority cell centres visited
    within tolerance_m by a waypoint.

    This is waypoint proximity, not camera coverage.
    """
    priority_cells = np.argwhere(W > threshold)

    if len(priority_cells) == 0:
        return 100.0

    if not waypoints:
        return 0.0

    covered = 0

    for i, j in priority_cells:
        cell_lat = float(grid_lat[i])
        cell_lon = float(grid_lon[j])

        for wp in waypoints:
            mean_lat = math.radians(
                (cell_lat + wp["lat"]) / 2
            )

            north = (wp["lat"] - cell_lat) * 111320
            east = (
                (wp["lon"] - cell_lon)
                * 111320
                * math.cos(mean_lat)
            )

            if math.hypot(north, east) <= tolerance_m:
                covered += 1
                break

    return 100.0 * covered / len(priority_cells)


def weighted_coverage_score(
    waypoints: list[dict],
    grid_lat: np.ndarray,
    grid_lon: np.ndarray,
    W: np.ndarray,
    tolerance_m: float = 0.25,
) -> float:
    """
    Sum weights of uniquely visited grid-cell centres,
    divided by route length.

    Units: inverse metres.
    """
    length = path_length_m(waypoints)

    if length <= 0:
        return 0.0

    score = 0.0

    for i, j in np.ndindex(W.shape):
        cell_lat = float(grid_lat[i])
        cell_lon = float(grid_lon[j])

        for wp in waypoints:
            mean_lat = math.radians(
                (cell_lat + wp["lat"]) / 2
            )

            north = (wp["lat"] - cell_lat) * 111320
            east = (
                (wp["lon"] - cell_lon)
                * 111320
                * math.cos(mean_lat)
            )

            if math.hypot(north, east) <= tolerance_m:
                score += float(W[i, j])
                break

    return score / length
```


### M3 planner run

Reads `outputs/semantic_corrosion_regions.geojson`. Writes `outputs/waypoints_baseline.json`, `outputs/waypoints_weighted.json`, `outputs/waypoints_priority.json`, `outputs/planning_metrics.json`, `outputs/m3_comparison.csv`, `outputs/weight_map.npy`, and `paper_figures/fig3_weight_heatmap.png`.

File: `m3_planning/run.py`

```python

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import geopandas as gpd
import matplotlib.pyplot as plt
import numpy as np
import yaml
from scipy.spatial import cKDTree

from m3_planning.evaluate import (
    path_length_m,
    flight_time_min,
    gsd_cm_per_pixel,
)
from m3_planning.grid_baseline import lawnmower
from m3_planning.priority_planner import plan_priority_only
from m3_planning.weight_map import build_weight_map
from m3_planning.weighted_planner import plan_weighted


def save_json(path: Path, data) -> None:
    path.write_text(
        json.dumps(data, indent=2),
        encoding="utf-8"
    )


def evaluate_route(
    waypoints,
    grid_lat,
    grid_lon,
    W,
    damage,
    threshold,
    speed,
    camera,
    tolerance_m=0.25,
):
    """
    Calculate preliminary offline route metrics.

    Coverage is based on horizontal waypoint proximity
    to grid-cell centres, not camera visibility.
    """

    length = path_length_m(waypoints)
    time_min = flight_time_min(waypoints, speed)

    if not waypoints:
        return {
            "path_length_m": 0.0,
            "flight_time_min": 0.0,
            "high_priority_coverage_pct": 0.0,
            "weighted_score_per_m": 0.0,
            "mean_gsd_at_damage_cm_px": None,
        }

    # Convert geographic coordinates into local metres
    origin_lat = float(np.mean(grid_lat))
    origin_lon = float(np.mean(grid_lon))

    metres_per_lat = 111320.0
    metres_per_lon = (
        111320.0 * np.cos(np.radians(origin_lat))
    )

    waypoint_xy = np.array([
        [
            (wp["lon"] - origin_lon) * metres_per_lon,
            (wp["lat"] - origin_lat) * metres_per_lat,
        ]
        for wp in waypoints
    ])

    tree = cKDTree(waypoint_xy)

    lat_mesh, lon_mesh = np.meshgrid(
        grid_lat,
        grid_lon,
        indexing="ij"
    )

    grid_xy = np.column_stack([
        (lon_mesh.ravel() - origin_lon) * metres_per_lon,
        (lat_mesh.ravel() - origin_lat) * metres_per_lat,
    ])

    distances, _ = tree.query(grid_xy)

    visited = distances <= tolerance_m
    priority = W.ravel() > threshold

    total_priority = int(priority.sum())

    if total_priority:
        high_coverage = (
            100.0 * np.sum(visited & priority)
            / total_priority
        )
    else:
        high_coverage = 100.0

    weighted_sum = float(
        np.sum(W.ravel()[visited])
    )

    weighted_score = (
        weighted_sum / length if length > 0 else 0.0
    )

    # Calculate theoretical GSD at corrosion locations
    # using altitude of nearest route waypoint.
    damage_xy = np.column_stack([
        (damage.lon.to_numpy() - origin_lon)
        * metres_per_lon,
        (damage.lat.to_numpy() - origin_lat)
        * metres_per_lat,
    ])

    damage_distances, nearest_indices = tree.query(
        damage_xy
    )

    gsd_values = []

    for distance, idx in zip(
        damage_distances,
        nearest_indices
    ):
        if distance > tolerance_m:
            continue

        altitude = float(waypoints[int(idx)]["alt"])

        gsd_values.append(
            gsd_cm_per_pixel(
                altitude_m=altitude,
                sensor_width_mm=camera["sensor_width_mm"],
                focal_length_mm=camera["focal_length_mm"],
                image_width_px=camera["image_width_px"],
            )
        )

    mean_gsd = (
        float(np.mean(gsd_values))
        if gsd_values else None
    )

    return {
        "path_length_m": round(length, 3),
        "flight_time_min": round(time_min, 3),
        "high_priority_coverage_pct": round(
            float(high_coverage), 2
        ),
        "weighted_score_per_m": round(
            weighted_score, 6
        ),
        "mean_gsd_at_damage_cm_px": (
            round(mean_gsd, 4)
            if mean_gsd is not None else None
        ),
        "damage_sites_sampled": len(gsd_values),
        "damage_sites_total": len(damage),
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--config",
        default="config.yaml"
    )
    args = parser.parse_args()

    cfg = yaml.safe_load(
        Path(args.config).read_text(encoding="utf-8")
    )

    out_dir = Path(cfg["data"]["output_dir"])
    out_dir.mkdir(parents=True, exist_ok=True)

    # Load georeferenced semantic corrosion regions
    damage_path = Path(cfg["data"]["corrosion_regions_geojson"])
    if not damage_path.is_absolute():
        damage_path = ROOT / damage_path
    damage = gpd.read_file(damage_path)

    if "severity" not in damage.columns:
        counts = damage["number_of_points"].astype(float)
        damage["severity"] = counts / counts.max()
        print("Severity taken from region point counts")

    required = {"lat", "lon", "severity"}
    missing = required - set(damage.columns)

    if missing:
        raise ValueError(
            f"Missing damage columns: {sorted(missing)}"
        )

    print("Corrosion regions:", len(damage))

    # Geographic planning bounds
    lat_min = damage.lat.min() - 0.0001
    lat_max = damage.lat.max() + 0.0001
    lon_min = damage.lon.min() - 0.0001
    lon_max = damage.lon.max() + 0.0001

    # Normal inspection grid: 0.5 m
    spacing_m = float(
        cfg["planning"].get("grid_step_normal", 0.5)
    )

    mean_lat = (lat_min + lat_max) / 2

    lat_step = spacing_m / 111320.0
    lon_step = spacing_m / (
        111320.0 * np.cos(np.radians(mean_lat))
    )

    grid_lat = np.arange(
        lat_min, lat_max, lat_step
    )
    grid_lon = np.arange(
        lon_min, lon_max, lon_step
    )

    print(
        "Planning grid:",
        len(grid_lat),
        "x",
        len(grid_lon)
    )

    print("Grid spacing:", spacing_m, "m")

    # Damage-priority weight map
    sigma = float(
        cfg["planning"]["influence_radius_sigma"]
    )

    W = build_weight_map(
        grid_lat,
        grid_lon,
        damage,
        sigma=sigma
    )

    np.save(
        out_dir / "weight_map.npy",
        W
    )

    threshold = float(
        cfg["planning"]["severity_threshold_high"]
    )
    normal_alt = float(
        cfg["planning"]["flight_altitude_normal"]
    )
    priority_alt = float(
        cfg["planning"]["flight_altitude_priority"]
    )
    speed = float(
        cfg["planning"]["drone_speed"]
    )

    # Baseline lawnmower path
    points = [
        (float(lat), float(lon))
        for i, lat in enumerate(grid_lat)
        for lon in (
            grid_lon if i % 2 == 0
            else grid_lon[::-1]
        )
    ]

    baseline = lawnmower(
        points,
        normal_alt,
        speed
    )

    # Weighted route
    weighted = plan_weighted(
        grid_lat,
        grid_lon,
        W,
        threshold,
        normal_alt,
        priority_alt,
        speed
    )

    # Priority-only route
    priority = plan_priority_only(
        grid_lat,
        grid_lon,
        W,
        threshold,
        priority_alt,
        speed
    )

    routes = {
        "baseline": baseline,
        "weighted": weighted,
        "priority": priority,
    }

    for name, route in routes.items():
        save_json(
            out_dir / f"waypoints_{name}.json",
            route
        )

    # Camera parameters from config.yaml
    sim = cfg["simulation"]

    camera = {
        "sensor_width_mm": float(
            sim["sensor_width_mm"]
        ),
        "focal_length_mm": float(
            sim["focal_length_mm"]
        ),
        "image_width_px": int(
            sim["image_width_px"]
        ),
    }

    # Calculate all five comparison metrics
    metrics = {}

    for name, route in routes.items():
        metrics[name] = evaluate_route(
            route,
            grid_lat,
            grid_lon,
            W,
            damage,
            threshold,
            speed,
            camera,
        )

    save_json(
        out_dir / "planning_metrics.json",
        metrics
    )

    # Save readable comparison table
    headings = [
        "Method",
        "Path length (m)",
        "Flight time (min)",
        "High-risk coverage (%)",
        "Weighted score (1/m)",
        "Mean GSD (cm/px)",
    ]

    lines = [",".join(headings)]

    for name, result in metrics.items():
        values = [
            name,
            result["path_length_m"],
            result["flight_time_min"],
            result["high_priority_coverage_pct"],
            result["weighted_score_per_m"],
            result["mean_gsd_at_damage_cm_px"],
        ]

        lines.append(
            ",".join(map(str, values))
        )

    (
        out_dir / "m3_comparison.csv"
    ).write_text(
        "\n".join(lines) + "\n",
        encoding="utf-8"
    )

    # Generate heatmap
    fig, ax = plt.subplots(figsize=(8, 6))

    image = ax.imshow(
        W,
        origin="lower",
        cmap="inferno",
        extent=[
            float(grid_lon.min()),
            float(grid_lon.max()),
            float(grid_lat.min()),
            float(grid_lat.max()),
        ],
        aspect="auto",
        vmin=0,
        vmax=1,
    )

    ax.set_xlabel("Longitude")
    ax.set_ylabel("Latitude")
    ax.set_title(
        f"Damage-priority weight map (sigma={sigma} m)"
    )

    fig.colorbar(
        image,
        ax=ax,
        label="Normalised priority weight"
    )

    fig.tight_layout()

    figure_dir = Path("paper_figures")
    figure_dir.mkdir(
        parents=True,
        exist_ok=True
    )

    fig.savefig(
        figure_dir / "fig3_weight_heatmap.png",
        dpi=300,
        bbox_inches="tight"
    )

    plt.close(fig)

    print("\nM3 planning completed.")

    for name, result in metrics.items():
        print(f"\n{name.upper()}")
        print("Waypoints:", len(routes[name]))
        print(
            "Path length:",
            result["path_length_m"],
            "m"
        )
        print(
            "Flight time:",
            result["flight_time_min"],
            "min"
        )
        print(
            "High-risk coverage:",
            result["high_priority_coverage_pct"],
            "%"
        )
        print(
            "Weighted score:",
            result["weighted_score_per_m"]
        )
        print(
            "Mean theoretical GSD:",
            result["mean_gsd_at_damage_cm_px"],
            "cm/px"
        )
        print(
            "Damage sites sampled:",
            result["damage_sites_sampled"],
            "/",
            result["damage_sites_total"]
        )

    print(
        "\nComparison saved:",
        out_dir / "m3_comparison.csv"
    )


if __name__ == "__main__":
    main()
```


### M3 damage check

Prints `outputs/semantic_corrosion_regions.geojson` before planning.

File: `m3_planning/02_check_damage_data.py`

```python
from pathlib import Path

import geopandas as gpd

damage_path = Path(__file__).resolve().parents[1] / "outputs" / "semantic_corrosion_regions.geojson"
damage = gpd.read_file(damage_path)

print("Number of regions:", len(damage))
print("Columns:", damage.columns.tolist())
print(damage.head())
print("CRS:", damage.crs)
```


### M4 GPS to NED

AirSim north-east-down conversion from the GPS origin.

File: `m4_simulation/gps_to_ned.py`

```python
from __future__ import annotations

import numpy as np


def gps_to_ned(lat: float, lon: float, alt: float, origin_lat: float, origin_lon: float, origin_alt: float) -> tuple[float, float, float]:
    R = 6378137.0
    dlat = np.radians(lat - origin_lat)
    dlon = np.radians(lon - origin_lon)
    north = dlat * R
    east = dlon * R * np.cos(np.radians(origin_lat))
    down = -(alt - origin_alt)
    return float(north), float(east), float(down)
```


### M4 GPS to NED test

Checks the origin and a point 10 m north.

File: `m4_simulation/test_gps_to_ned.py`

```python
from gps_to_ned import gps_to_ned
import numpy as np

origin_lat = 51.516701
origin_lon = -3.247509
origin_alt = 19.0

print("Bridge centre:")
print(gps_to_ned(origin_lat, origin_lon, origin_alt,
                 origin_lat, origin_lon, origin_alt))

lat_10m_north = origin_lat + (10 / 6378137.0) * (180 / np.pi)

print("10 m north:")
print(gps_to_ned(lat_10m_north, origin_lon, origin_alt,
                 origin_lat, origin_lon, origin_alt))
```


### M4 flight script

Reads waypoints and writes a flight log. This copy records the NED position and theoretical GSD without an AirSim connection.

File: `m4_simulation/fly.py`

```python
from __future__ import annotations

import argparse
import csv
import json
import time
from pathlib import Path

import yaml

from m4_simulation.gps_to_ned import gps_to_ned


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="config.yaml")
    parser.add_argument("--waypoints", required=True)
    parser.add_argument("--log", required=True)
    args = parser.parse_args()

    cfg = yaml.safe_load(Path(args.config).read_text(encoding="utf-8"))
    orig = cfg["gps"]
    sim_cfg = cfg["simulation"]

    wps = json.loads(Path(args.waypoints).read_text(encoding="utf-8"))
    log_path = Path(args.log)
    log_path.parent.mkdir(parents=True, exist_ok=True)

    # Placeholder logger that mirrors expected schema when AirSim is not connected.
    with log_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["wp_id", "lat", "lon", "alt", "north", "east", "down", "collision", "gsd_cm"])
        for i, wp in enumerate(wps):
            n, e, d = gps_to_ned(wp["lat"], wp["lon"], wp["alt"], orig["origin_lat"], orig["origin_lon"], orig["origin_alt"])
            gsd = (sim_cfg["sensor_width_mm"] * wp["alt"]) / (sim_cfg["focal_length_mm"] * sim_cfg["image_width_px"]) * 100
            writer.writerow([i, wp["lat"], wp["lon"], wp["alt"], round(n, 3), round(e, 3), round(d, 3), 0, round(gsd, 3)])
            time.sleep(0.01)
    print(f"Wrote dry-run flight log: {log_path}")


if __name__ == "__main__":
    main()
```


### M4 live drone test

AirSim takeoff and a short move. Requires AirSim to be running.

File: `test_drone.py`

```python
import airsim
import time

client = airsim.MultirotorClient()
client.confirmConnection()

client.enableApiControl(True)
client.armDisarm(True)

print("Taking off...")
client.takeoffAsync(timeout_sec=8).join()

print("Small upward movement...")
client.moveByVelocityZAsync(0, 0, -5, 3, 3).join()

print("Move forward briefly...")
client.moveByVelocityAsync(2, 0, 0, 3).join()

print("Hover...")
client.hoverAsync().join()
time.sleep(2)

print("Done - leaving drone in API control")
```


### M4 metrics collection

Reads `m4_simulation/logs/flight_*.csv` and writes `simulation_metrics.json`.

File: `m4_simulation/collect_metrics.py`

```python
from __future__ import annotations

import argparse
import json
from pathlib import Path

import pandas as pd
import yaml


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="config.yaml")
    args = parser.parse_args()
    cfg = yaml.safe_load(Path(args.config).read_text(encoding="utf-8"))
    out_dir = Path(cfg["data"]["output_dir"])
    logs_dir = Path("m4_simulation/logs")
    logs_dir.mkdir(parents=True, exist_ok=True)

    csvs = list(logs_dir.glob("flight_*.csv"))
    if not csvs:
        (out_dir / "simulation_metrics.json").write_text(json.dumps({"note": "No logs found yet."}, indent=2), encoding="utf-8")
        print("No logs found. Skipped aggregation.")
        return

    df = pd.concat((pd.read_csv(p) for p in csvs), ignore_index=True)
    metrics = {
        "runs": len(csvs),
        "waypoints_total": int(len(df)),
        "collisions_total": int(df["collision"].sum()),
        "gsd_mean_cm": float(df["gsd_cm"].mean()),
    }
    (out_dir / "simulation_metrics.json").write_text(json.dumps(metrics, indent=2), encoding="utf-8")
    print(f"Saved {out_dir / 'simulation_metrics.json'}")


if __name__ == "__main__":
    main()
```

