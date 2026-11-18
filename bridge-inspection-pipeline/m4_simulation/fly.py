from __future__ import annotations

import argparse
import csv
import json
import time
from pathlib import Path

import yaml

from m4_simulation.gps_to_ned import gps_to_ned


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="config.yaml")
    parser.add_argument("--waypoints", required=True)
    parser.add_argument("--log", required=True)
    args = parser.parse_args()

    cfg = yaml.safe_load(Path(args.config).read_text(encoding="utf-8"))
    orig = cfg["gps"]
    sim_cfg = cfg["simulation"]

    wps = json.loads(Path(args.waypoints).read_text(encoding="utf-8"))
    log_path = Path(args.log)
    log_path.parent.mkdir(parents=True, exist_ok=True)

    # Placeholder logger that mirrors expected schema when AirSim is not connected.
    with log_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["wp_id", "lat", "lon", "alt", "north", "east", "down", "collision", "gsd_cm"])
        for i, wp in enumerate(wps):
            n, e, d = gps_to_ned(wp["lat"], wp["lon"], wp["alt"], orig["origin_lat"], orig["origin_lon"], orig["origin_alt"])
            gsd = (sim_cfg["sensor_width_mm"] * wp["alt"]) / (sim_cfg["focal_length_mm"] * sim_cfg["image_width_px"]) * 100
            writer.writerow([i, wp["lat"], wp["lon"], wp["alt"], round(n, 3), round(e, 3), round(d, 3), 0, round(gsd, 3)])
            time.sleep(0.01)
    print(f"Wrote dry-run flight log: {log_path}")


if __name__ == "__main__":
    main()
