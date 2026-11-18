"""Convert the three Cesium checkpoints into Blender coordinates.

Cesium / CloudCompare: X east, Y up, Z south.
Blender / blosm:       X east, Y north, Z up.

    X_B =  X_C
    Y_B = -Z_C
    Z_B =  Y_C

Latitude and longitude use the Blender scene origin printed in the
console (the axis cross), not a point on the deck. The scene height
offset is vertical only and is not added here.
"""

from __future__ import annotations

import math
from pathlib import Path

import yaml

from validate import checkpoints

EARTH_RADIUS_M = 6378137.0


def cesium_to_blender(x_c: float, y_c: float, z_c: float) -> tuple[float, float, float]:
    return x_c, -z_c, y_c


def blender_to_gps(x_b: float, y_b: float, origin_lat: float, origin_lon: float) -> tuple[float, float]:
    # Blender X is east, Blender Y is north.
    lat = origin_lat + math.degrees(y_b / EARTH_RADIUS_M)
    lon = origin_lon + math.degrees(
        x_b / (EARTH_RADIUS_M * math.cos(math.radians(origin_lat)))
    )
    return lat, lon


def main() -> None:
    config_path = Path(__file__).resolve().parents[1] / "config.yaml"
    with open(config_path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    origin_lat = float(cfg["gps"]["origin_lat"])
    origin_lon = float(cfg["gps"]["origin_lon"])

    print(f"Scene origin latitude: {origin_lat:.15f}")
    print(f"Scene origin longitude: {origin_lon:.15f}")

    for name, points in checkpoints.items():
        cesium = points["Cesium"]
        x_c, y_c, z_c = cesium["x"], cesium["y"], cesium["z"]
        x_b, y_b, z_b = cesium_to_blender(x_c, y_c, z_c)
        lat, lon = blender_to_gps(x_b, y_b, origin_lat, origin_lon)
        print(f"\n{name}")
        print(f"Cesium X: {x_c:.6f} m")
        print(f"Cesium Y: {y_c:.6f} m")
        print(f"Cesium Z: {z_c:.6f} m")
        print(f"Blender X: {x_b:.6f} m")
        print(f"Blender Y: {y_b:.6f} m")
        print(f"Blender Z: {z_b:.6f} m")
        print(f"Latitude: {lat:.8f}")
        print(f"Longitude: {lon:.8f}")


if __name__ == "__main__":
    main()
