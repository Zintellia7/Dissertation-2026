from __future__ import annotations

import argparse
import json
from pathlib import Path

import pandas as pd
import yaml


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="config.yaml")
    args = parser.parse_args()
    cfg = yaml.safe_load(Path(args.config).read_text(encoding="utf-8"))
    out_dir = Path(cfg["data"]["output_dir"])
    logs_dir = Path("m4_simulation/logs")
    logs_dir.mkdir(parents=True, exist_ok=True)

    csvs = list(logs_dir.glob("flight_*.csv"))
    if not csvs:
        (out_dir / "simulation_metrics.json").write_text(json.dumps({"note": "No logs found yet."}, indent=2), encoding="utf-8")
        print("No logs found. Skipped aggregation.")
        return

    df = pd.concat((pd.read_csv(p) for p in csvs), ignore_index=True)
    metrics = {
        "runs": len(csvs),
        "waypoints_total": int(len(df)),
        "collisions_total": int(df["collision"].sum()),
        "gsd_mean_cm": float(df["gsd_cm"].mean()),
    }
    (out_dir / "simulation_metrics.json").write_text(json.dumps(metrics, indent=2), encoding="utf-8")
    print(f"Saved {out_dir / 'simulation_metrics.json'}")


if __name__ == "__main__":
    main()
