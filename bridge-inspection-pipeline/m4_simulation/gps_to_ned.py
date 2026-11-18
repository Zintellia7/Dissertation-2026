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
