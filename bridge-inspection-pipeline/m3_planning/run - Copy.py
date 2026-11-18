from __future__ import annotations

import argparse
import json
from pathlib import Path

import geopandas as gpd
import matplotlib.pyplot as plt
import numpy as np
import yaml

from m3_planning.evaluate import path_length_m
from m3_planning.grid_baseline import lawnmower
from m3_planning.priority_planner import plan_priority_only
from m3_planning.weight_map import build_weight_map
from m3_planning.weighted_planner import plan_weighted


def save_json(path: Path, data: list[dict]) -> None:
    path.write_text(
        json.dumps(data, indent=2),
        encoding="utf-8"
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="config.yaml")
    args = parser.parse_args()

    # Load configuration
    cfg = yaml.safe_load(
        Path(args.config).read_text(encoding="utf-8")
    )

    out_dir = Path(cfg["data"]["output_dir"])
    out_dir.mkdir(parents=True, exist_ok=True)

    # Load corrosion damage regions
    dmg = gpd.read_file(out_dir / "damage_geo.geojson")

    required_columns = {"lat", "lon", "severity"}
    missing = required_columns - set(dmg.columns)

    if missing:
        raise ValueError(
            f"Damage GeoJSON is missing columns: {sorted(missing)}"
        )

    print("Corrosion regions:", len(dmg))

    # Establish planning bounds
    lat_min = dmg.lat.min() - 0.0001
    lat_max = dmg.lat.max() + 0.0001

    lon_min = dmg.lon.min() - 0.0001
    lon_max = dmg.lon.max() + 0.0001

    # Generate planning grid with approximately 0.5 m spacing
    grid_spacing_m = 0.5

    mean_lat = (lat_min + lat_max) / 2

    lat_step = grid_spacing_m / 111320

    lon_step = grid_spacing_m / (
        111320 * np.cos(np.radians(mean_lat))
    )

    grid_lat = np.arange(lat_min, lat_max, lat_step)
    grid_lon = np.arange(lon_min, lon_max, lon_step)

    print("Planning grid:", len(grid_lat), "x", len(grid_lon))
    print("Grid spacing:", grid_spacing_m, "m")

    # Build corrosion-priority weight map
    sigma = float(
        cfg["planning"]["influence_radius_sigma"]
    )

    W = build_weight_map(
        grid_lat,
        grid_lon,
        dmg,
        sigma=sigma
    )

    np.save(out_dir / "weight_map.npy", W)

    print("Weight map saved.")
    print("Sigma:", sigma, "m")

    # Planning parameters
    threshold = float(
        cfg["planning"]["severity_threshold_high"]
    )

    alt_normal = float(
        cfg["planning"]["flight_altitude_normal"]
    )

    alt_priority = float(
        cfg["planning"]["flight_altitude_priority"]
    )

    speed = float(
        cfg["planning"]["drone_speed"]
    )

    # Baseline boustrophedon route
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
        alt_normal,
        speed
    )

    # Damage-weighted route
    weighted = plan_weighted(
        grid_lat,
        grid_lon,
        W,
        threshold,
        alt_normal,
        alt_priority,
        speed
    )

    # Priority-only route
    priority = plan_priority_only(
        grid_lat,
        grid_lon,
        W,
        threshold,
        alt_priority,
        speed
    )

    # Save GPS waypoints
    save_json(
        out_dir / "waypoints_baseline.json",
        baseline
    )

    save_json(
        out_dir / "waypoints_weighted.json",
        weighted
    )

    save_json(
        out_dir / "waypoints_priority.json",
        priority
    )

    # Calculate preliminary path lengths
    metrics = {
        "baseline_length_m": path_length_m(baseline),
        "weighted_length_m": path_length_m(weighted),
        "priority_length_m": path_length_m(priority),
    }

    (out_dir / "planning_metrics.json").write_text(
        json.dumps(metrics, indent=2),
        encoding="utf-8"
    )

    # Plot weight-map heatmap
    fig, ax = plt.subplots(figsize=(8, 6))

    image = ax.imshow(
        W,
        origin="lower",
        cmap="inferno",
        extent=[
            float(grid_lon.min()),
            float(grid_lon.max()),
            float(grid_lat.min()),
            float(grid_lat.max())
        ],
        aspect="auto",
        vmin=0,
        vmax=1
    )

    ax.set_xlabel("Longitude (degrees)")
    ax.set_ylabel("Latitude (degrees)")
    ax.set_title(
        f"Corrosion-priority weight map (sigma = {sigma} m)"
    )

    fig.colorbar(
        image,
        ax=ax,
        label="Normalised inspection-priority weight"
    )

    fig.tight_layout()

    figure_dir = Path("paper_figures")
    figure_dir.mkdir(parents=True, exist_ok=True)

    fig.savefig(
        figure_dir / "fig3_weight_heatmap.png",
        dpi=300,
        bbox_inches="tight"
    )

    plt.close(fig)

    print("\nSaved planning outputs.")
    print("Baseline waypoints:", len(baseline))
    print("Weighted waypoints:", len(weighted))
    print("Priority waypoints:", len(priority))
    print("Heatmap saved to paper_figures.")


if __name__ == "__main__":
    main()
