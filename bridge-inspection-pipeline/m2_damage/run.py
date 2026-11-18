from __future__ import annotations

import argparse
import sys
from pathlib import Path

import geopandas as gpd
import pandas as pd
import yaml
from shapely.geometry import Point

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from m2_damage.export_geojson_semantic import local_to_gps  # noqa: E402
from m2_damage.visualise import save_severity_plot  # noqa: E402


def _resolve(root: Path, path_value: str) -> Path:
    path = Path(path_value)
    if path.is_absolute():
        return path
    return root / path


def _severity(df: pd.DataFrame) -> pd.Series:
    if "severity" in df.columns:
        return df["severity"].astype(float)
    if "cluster_id" not in df.columns:
        return pd.Series(1.0, index=df.index)
    real = df["cluster_id"] >= 0
    sizes = df.loc[real].groupby("cluster_id").size()
    max_size = float(sizes.max()) if len(sizes) else 1.0
    return df["cluster_id"].map(sizes).fillna(1.0) / max_size


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="config.yaml")
    args = parser.parse_args()

    config_path = Path(args.config).resolve()
    cfg = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    root = config_path.parent
    out_dir = _resolve(root, cfg["data"]["output_dir"])
    out_dir.mkdir(parents=True, exist_ok=True)

    df = pd.read_csv(_resolve(root, cfg["data"]["damage_csv"]))
    origin_lat = float(cfg["gps"]["origin_lat"])
    origin_lon = float(cfg["gps"]["origin_lon"])
    origin_alt = float(cfg["gps"]["origin_alt"])

    x_name = "x_local" if "x_local" in df.columns else "x"
    y_name = "y_local" if "y_local" in df.columns else "y"
    z_name = "z_local" if "z_local" in df.columns else "z"
    severity = _severity(df)

    rows = []
    for index, record in df.iterrows():
        lat, lon = local_to_gps(float(record[x_name]), float(record[z_name]), origin_lat, origin_lon)
        rows.append(
            {
                "id": int(record.id),
                "lat": float(lat),
                "lon": float(lon),
                "alt": origin_alt,
                "local_y": float(record[y_name]),
                "severity": float(severity.loc[index]),
                "defect_type": str(record.defect_type),
                "cluster_id": int(record.cluster_id) if "cluster_id" in df.columns else -1,
                "geometry": Point(float(lon), float(lat)),
            }
        )

    gdf = gpd.GeoDataFrame(rows, crs="EPSG:4326")
    geojson = _resolve(root, cfg["data"].get("damage_geojson", str(out_dir / "damage_geo.geojson")))
    geojson.parent.mkdir(parents=True, exist_ok=True)
    gdf.to_file(geojson, driver="GeoJSON")
    save_severity_plot(str(geojson), str(root / "paper_figures" / "fig2_damage_map.png"))
    print(f"Exported {len(gdf)} points to {geojson}")
    print(f"Severity range: {gdf.severity.min():.4f} to {gdf.severity.max():.4f}")


if __name__ == "__main__":
    main()
