from __future__ import annotations

import numpy as np


def build_weight_map(grid_lat: np.ndarray, grid_lon: np.ndarray, damage_df, sigma: float = 1.5) -> np.ndarray:
    W = np.zeros((len(grid_lat), len(grid_lon)))
    for _, dmg in damage_df.iterrows():
        dlat = grid_lat[:, None] - dmg.lat
        dlon = grid_lon[None, :] - dmg.lon
        dist = np.sqrt((dlat * 111320) ** 2 + (dlon * 111320 * np.cos(np.radians(dmg.lat))) ** 2)
        W += dmg.severity * np.exp(-(dist**2) / (2 * sigma**2))
    return W / (W.max() + 1e-9)
