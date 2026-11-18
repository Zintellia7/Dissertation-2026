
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
