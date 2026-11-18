from pathlib import Path

import geopandas as gpd

damage_path = Path(__file__).resolve().parents[1] / "outputs" / "semantic_corrosion_regions.geojson"
damage = gpd.read_file(damage_path)

print("Number of regions:", len(damage))
print("Columns:", damage.columns.tolist())
print(damage.head())
print("CRS:", damage.crs)