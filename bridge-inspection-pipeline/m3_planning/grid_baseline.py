from __future__ import annotations
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
# Bridge measurements (metres)
BRIDGE_LENGTH_M = 54.11
DECK_WIDTH_M = 2.467244
GRID_STEP_M = 0.5
def cell_edges(extent_m: float, step_m: float) -> np.ndarray:
    n_cells = int(np.ceil(extent_m / step_m))
    edges = np.arange(n_cells + 1) * step_m
    edges[-1] = extent_m
    return edges
def build_grid(x_edges: np.ndarray, y_edges: np.ndarray) -> np.ndarray:
    x_centres = (x_edges[:-1] + x_edges[1:]) / 2
    y_centres = (y_edges[:-1] + y_edges[1:]) / 2
    x_sizes = np.diff(x_edges)
    y_sizes = np.diff(y_edges)
    xc, yc = np.meshgrid(x_centres, y_centres, indexing="ij")
    dx, dy = np.meshgrid(x_sizes, y_sizes, indexing="ij")
    return np.stack([xc, yc, dx, dy], axis=-1)
def plot_grid(grid: np.ndarray, path: str) -> None:
    fig, (ax_full, ax_end) = plt.subplots(2, 1, figsize=(14, 5))
    for ax in (ax_full, ax_end):
        for xc, yc, dx, dy in grid.reshape(-1, 4):
            partial = dx < GRID_STEP_M or dy < GRID_STEP_M
            ax.add_patch(Rectangle((xc - dx / 2, yc - dy / 2), dx, dy,
                                   facecolor="orange" if partial else "lightsteelblue",
                                   edgecolor="black", linewidth=0.4))
        ax.set_aspect("equal")
        ax.set_ylim(0, DECK_WIDTH_M)
        ax.set_ylabel("Across deck (m)")
    ax_full.set_xlim(0, BRIDGE_LENGTH_M)
    ax_full.set_title(f"Bridge deck grid: {grid.shape[0]} x {grid.shape[1]} cells "
                      f"at {GRID_STEP_M} m (orange = partial cells)")
    ax_end.set_xlim(BRIDGE_LENGTH_M - 3, BRIDGE_LENGTH_M)
    ax_end.set_title("Close-up of the last 3 m")
    ax_end.set_xlabel("Along bridge (m)")
    fig.tight_layout()
    fig.savefig(path, dpi=300)
    plt.close(fig)
def lawnmower(points: list[tuple[float, float]],
              alt: float, speed: float) -> list[dict]:
    waypoints = []
    for i, (lat, lon) in enumerate(points):
        waypoints.append({
            "lat": lat,
            "lon": lon,
            "alt": alt,
            "speed": speed,
            "wp_id": i
        })
    return waypoints
if __name__ == "__main__":
    x_edges = cell_edges(BRIDGE_LENGTH_M, GRID_STEP_M)
    y_edges = cell_edges(DECK_WIDTH_M, GRID_STEP_M)
    print("Along-bridge cells:", len(x_edges) - 1)
    print("Across-deck cells:", len(y_edges) - 1)
    print("Total grid cells:",
          (len(x_edges) - 1) * (len(y_edges) - 1))
    print("Last cell length:",
          round(x_edges[-1] - x_edges[-2], 4), "m")
    print("Last cell width:",
          round(y_edges[-1] - y_edges[-2], 6), "m")
    grid = build_grid(x_edges, y_edges)
    print("Grid array shape:", grid.shape)
    print("First cell [x, y, length, width]:", grid[0, 0])
    print("Last cell  [x, y, length, width]:", grid[-1, -1])
    deck_area = (grid[..., 2] * grid[..., 3]).sum()
    print("Deck area from cells:", round(float(deck_area), 4), "m²",
          "| expected:", round(BRIDGE_LENGTH_M * DECK_WIDTH_M, 4), "m²")
    np.save("outputs/bridge_grid.npy", grid)
    print("Saved outputs/bridge_grid.npy")
    is_partial = (grid[..., 2] < GRID_STEP_M) | (grid[..., 3] < GRID_STEP_M)
    print("Partial cells:", int(is_partial.sum()), "| full cells:", int((~is_partial).sum()))
    plot_grid(grid, "outputs/bridge_grid.png")
    print("Saved outputs/bridge_grid.png")