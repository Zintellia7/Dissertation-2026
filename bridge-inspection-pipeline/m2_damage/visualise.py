from __future__ import annotations

from pathlib import Path

import geopandas as gpd
import matplotlib.pyplot as plt


def save_severity_plot(geojson_path: str, output_png: str) -> None:
    gdf = gpd.read_file(geojson_path)
    ax = gdf.plot(column="severity", legend=True, figsize=(8, 6), cmap="inferno")
    ax.set_title("Damage Severity Map")
    plt.tight_layout()
    Path(output_png).parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(output_png, dpi=300)
