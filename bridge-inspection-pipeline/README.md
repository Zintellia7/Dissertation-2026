# Bridge UAV Inspection Pipeline

End-to-end scaffold for georeferencing bridge defects, generating inspection paths, and preparing AirSim simulation runs.

## Quick Start

```bash
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
python pipeline.py --config config.yaml
```

## Repo Layout

- `m1_registration`: point-cloud registration and transform export
- `m2_damage`: defect georeferencing and GeoJSON export
- `m3_planning`: baseline/weighted/priority waypoint planning
- `m4_simulation`: AirSim-facing waypoint execution and log aggregation

Edit only `config.yaml` to switch datasets.
