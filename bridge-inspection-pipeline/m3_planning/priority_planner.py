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
