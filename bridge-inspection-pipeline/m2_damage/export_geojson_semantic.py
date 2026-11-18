from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import pandas as pd
import yaml

EARTH_RADIUS_M = 6378137.0


def local_to_gps(x, z, origin_lat, origin_lon):
    # blosm local frame: x = east, z = south, so north = -z
    east = x
    north = -z
    lat = origin_lat + math.degrees(north / EARTH_RADIUS_M)
    lon = origin_lon + math.degrees(
        east / (EARTH_RADIUS_M * math.cos(math.radians(origin_lat)))
    )
    return lat, lon


def write_geojson(features, name, path):
    collection = {
        "type": "FeatureCollection",
        "name": name,
        "crs": {
            "type": "name",
            "properties": {"name": "urn:ogc:def:crs:OGC:1.3:CRS84"},
        },
        "features": features,
    }
    with open(path, "w", encoding="utf-8") as f:
        json.dump(collection, f, indent=1)


def point_feature(lat, lon, properties):
    return {
        "type": "Feature",
        "properties": properties,
        "geometry": {"type": "Point", "coordinates": [lon, lat]},
    }


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Export semantic corrosion points and regions to GeoJSON for QGIS."
    )
    parser.add_argument("--config", default="config_semantic.yaml")
    args = parser.parse_args()

    with open(args.config, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    origin_lat = cfg["gps"]["origin_lat"]
    origin_lon = cfg["gps"]["origin_lon"]
    data = cfg["data"]

    points = pd.read_csv(data["corrosion_clustered_csv"])
    regions = pd.read_csv(data["corrosion_regions_csv"])

    point_features = []
    for row in points.itertuples(index=False):
        lat, lon = local_to_gps(row.x, row.z, origin_lat, origin_lon)
        point_features.append(point_feature(lat, lon, {
            "id": int(row.id),
            "cluster_id": int(row.cluster_id),
            "defect_type": row.defect_type,
            "lat": lat,
            "lon": lon,
            "local_x": float(row.x),
            "local_y": float(row.y),
            "local_z": float(row.z),
            "red": int(row.red),
            "green": int(row.green),
            "blue": int(row.blue),
        }))

    region_features = []
    for row in regions.itertuples(index=False):
        lat, lon = local_to_gps(row.centre_x, row.centre_z, origin_lat, origin_lon)
        region_features.append(point_feature(lat, lon, {
            "cluster_id": int(row.cluster_id),
            "defect_type": "corrosion",
            "number_of_points": int(row.number_of_points),
            "lat": lat,
            "lon": lon,
            "centre_x": float(row.centre_x),
            "centre_y": float(row.centre_y),
            "centre_z": float(row.centre_z),
            "x_extent": float(row.x_extent),
            "y_extent": float(row.y_extent),
            "z_extent": float(row.z_extent),
            "max_extent": float(row.max_extent),
        }))

    points_path = Path(data["corrosion_points_geojson"])
    regions_path = Path(data["corrosion_regions_geojson"])
    points_path.parent.mkdir(parents=True, exist_ok=True)

    write_geojson(point_features, "semantic_corrosion_points", points_path)
    write_geojson(region_features, "semantic_corrosion_regions", regions_path)

    lats = [f["geometry"]["coordinates"][1] for f in point_features]
    lons = [f["geometry"]["coordinates"][0] for f in point_features]

    print("\n--- SEMANTIC GEOJSON EXPORT ---")
    print(f"Config: {args.config}")
    print(f"GPS origin: {origin_lat}, {origin_lon}")
    print(f"Corrosion points: {len(point_features)}")
    print(f"Corrosion regions: {len(region_features)}")
    print(f"Latitude range: {min(lats):.7f} to {max(lats):.7f}")
    print(f"Longitude range: {min(lons):.7f} to {max(lons):.7f}")
    print("\nFiles saved:")
    print(points_path)
    print(regions_path)


if __name__ == "__main__":
    main()
