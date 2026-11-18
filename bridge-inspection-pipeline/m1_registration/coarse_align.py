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
