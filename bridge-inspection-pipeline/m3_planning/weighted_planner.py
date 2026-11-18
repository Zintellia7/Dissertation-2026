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
