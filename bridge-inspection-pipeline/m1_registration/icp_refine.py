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

