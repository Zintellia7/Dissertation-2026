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
