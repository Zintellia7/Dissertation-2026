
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


def save_weight_heatmap(path: Path, W, grid_lat, grid_lon, sigma: float) -> None:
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
    ax.ticklabel_format(useOffset=False, style="plain")
    ax.xaxis.set_major_formatter(
        plt.FuncFormatter(lambda value, _pos: f"{value:.5f}")
    )
    ax.yaxis.set_major_formatter(
        plt.FuncFormatter(lambda value, _pos: f"{value:.5f}")
    )
    ax.set_title(f"Damage-priority weight map (sigma={sigma:g} m)")
    fig.colorbar(image, ax=ax, label="Normalised priority weight")
    fig.tight_layout()
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)


def save_path_comparison(
    path: Path,
    grid_lat,
    grid_lon,
    W,
    damage,
    routes,
    metrics,
    threshold,
) -> None:
    """Draw the three inspection paths on one east-north plan."""
    origin_lat = float(np.mean(grid_lat))
    origin_lon = float(np.mean(grid_lon))
    metres_per_lat = 111320.0
    metres_per_lon = 111320.0 * np.cos(np.radians(origin_lat))

    def to_xy(lat, lon):
        east = (np.asarray(lon, dtype=float) - origin_lon) * metres_per_lon
        north = (np.asarray(lat, dtype=float) - origin_lat) * metres_per_lat
        return east, north

    damage_east, damage_north = to_xy(
        damage.lat.to_numpy(),
        damage.lon.to_numpy(),
    )
    high_rows, high_cols = np.where(W > threshold)
    high_east, high_north = to_xy(
        grid_lat[high_rows],
        grid_lon[high_cols],
    )

    panels = (
        ("baseline", "Baseline", "tab:blue"),
        ("weighted", "Weighted", "tab:orange"),
        ("priority", "Priority-only", "tab:red"),
    )
    fig, axes = plt.subplots(1, 3, figsize=(12, 4), sharex=True, sharey=True)
    for ax, (key, title, colour) in zip(axes, panels):
        route = routes[key]
        east, north = to_xy(
            [wp["lat"] for wp in route],
            [wp["lon"] for wp in route],
        )
        ax.plot(east, north, color=colour, linewidth=0.4)
        if key == "priority" and len(high_east):
            ax.scatter(
                high_east,
                high_north,
                s=8,
                c="red",
                linewidths=0,
                zorder=2,
            )
        ax.scatter(
            damage_east,
            damage_north,
            s=18,
            facecolors="none",
            edgecolors="black",
            linewidths=0.6,
            zorder=3,
        )
        length = metrics[key]["path_length_m"]
        ax.set_title(f"{title}\n{length:.1f} m, {len(route)} waypoints")
        ax.set_aspect("equal", adjustable="box")
        ax.set_xlabel("East (m)")
    axes[0].set_ylabel("North (m)")
    fig.tight_layout()
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)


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

    figure_dir = Path("paper_figures")
    figure_dir.mkdir(parents=True, exist_ok=True)

    # 1.5 m is the planning value. 0.5 m and 2.0 m are comparison figures.
    for option in (0.5, 1.5, 2.0):
        option_map = W if option == sigma else build_weight_map(
            grid_lat, grid_lon, damage, sigma=option
        )
        save_weight_heatmap(
            figure_dir / f"fig3_weight_heatmap_{option:.1f}.png",
            option_map,
            grid_lat,
            grid_lon,
            option,
        )
        if option == 1.5:
            save_weight_heatmap(
                figure_dir / "fig3_weight_heatmap.png",
                option_map,
                grid_lat,
                grid_lon,
                option,
            )

    save_path_comparison(
        figure_dir / "fig4_path_comparison.png",
        grid_lat,
        grid_lon,
        W,
        damage,
        routes,
        metrics,
        threshold,
    )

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
