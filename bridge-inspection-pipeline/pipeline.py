from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path


STEPS = [
    ("M1 registration", "m1_registration/run.py"),
    ("M2 damage georeferencing", "m2_damage/run.py"),
    ("M3 path planning", "m3_planning/run.py"),
]


def run_step(name: str, script: str, config: str) -> None:
    print(f"\n=== {name} ===")
    cmd = [sys.executable, script, "--config", config]
    subprocess.run(cmd, check=True)


def main() -> None:
    parser = argparse.ArgumentParser(description="Bridge UAV inspection pipeline runner")
    parser.add_argument("--config", default="config.yaml")
    parser.add_argument("--skip-m4", action="store_true", help="Skip simulation helper step")
    args = parser.parse_args()

    Path("outputs").mkdir(exist_ok=True)
    for name, script in STEPS:
        run_step(name, script, args.config)

    if not args.skip_m4:
        run_step("M4 simulation prep", "m4_simulation/collect_metrics.py", args.config)

    print("\nPipeline completed.")


if __name__ == "__main__":
    main()
