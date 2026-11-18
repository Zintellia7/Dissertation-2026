
from __future__ import annotations

import math

import numpy as np

# Final alignment checkpoint coordinates
# All coordinates are in metres, in the same reference frame.

# Cesium and the bridge cloud use the same axes: x east, y up, z south.
checkpoints = {
    "Checkpoint 1 - First bridge end": {
        "3DGS": {"x": -13.039976, "y": 78.061562, "z": 26.681152},
        "Cesium": {"x": -10.538328, "y": 77.965775, "z": 27.364361},
    },
    "Checkpoint 2 - Opposite bridge end": {
        "3DGS": {"x": 11.442516, "y": 78.964355, "z": -20.704086},
        "Cesium": {"x": 13.909409, "y": 78.937218, "z": -20.132351},
    },
    "Checkpoint 3 - Midspan truss connection": {
        "3DGS": {"x": -0.076781, "y": 81.826912, "z": 5.314130},
        "Cesium": {"x": 0.619047, "y": 81.443146, "z": 5.610061},
    },
}


def as_xyz(point: dict) -> np.ndarray:
    return np.array([point["x"], point["y"], point["z"]], dtype=float)


def mean_error_m(errors_m: list[float]) -> float:
    if not errors_m:
        return math.nan
    return sum(errors_m) / len(errors_m)


def rmse_m(errors_m: list[float]) -> float:
    if not errors_m:
        return math.nan
    return math.sqrt(sum(e**2 for e in errors_m) / len(errors_m))


def validate_checkpoints():
    errors = []

    for name, points in checkpoints.items():
        source = as_xyz(points["3DGS"])
        reference = as_xyz(points["Cesium"])

        difference = source - reference
        distance = float(np.linalg.norm(difference))

        errors.append(distance)

        print(f"\n{name}")
        print(f"Delta X: {difference[0]:.6f} m")
        print(f"Delta Y: {difference[1]:.6f} m")
        print(f"Delta Z: {difference[2]:.6f} m")
        print(f"Positional error: {distance:.6f} m")

    print("\n--- Overall validation ---")
    print(f"Mean error: {mean_error_m(errors):.6f} m")
    print(f"Checkpoint RMSE: {rmse_m(errors):.6f} m")


if __name__ == "__main__":
    validate_checkpoints()
