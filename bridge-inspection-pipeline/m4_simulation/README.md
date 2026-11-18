# M4 Simulation

This module contains AirSim execution helpers and log aggregation.

Run flight:

```bash
python m4_simulation/fly.py --config config.yaml --waypoints outputs/waypoints_weighted.json --log m4_simulation/logs/flight_weighted_run1.csv
```

GPS → NED validation completed.

Bridge centre test:
Expected: (0, 0, 0)
Result: (0.0, 0.0, -0.0)

10 m north test:
Expected: (10, 0, 0)
Result: (10.000000000143615, 0.0, -0.0)

Status: Passed.

## 90° rotation

AirSim moves in NED: X north, Y east, Z down. A CesiumGeoreference with rotation 0 uses Unreal X east, Y south, Z up. Those differ by one right angle about Z.

The rotation is on the CesiumGeoreference actor only:

| | X / Roll | Y / Pitch | Z / Yaw |
|---|---:|---:|---:|
| CesiumGeoreference | 0 | 0 | +90 |

+90° yaw turns the georeference so Unreal X is north, Y is east, and Z is up. A child stored in east, south, up centimetres is then carried into that frame. `gps_to_ned` already returns north, east, down in metres, so no extra 90° is applied in code.

The bridge mesh is a child of CesiumGeoreference. Its own rotation is only the CloudCompare conversion from `cloudcompare_to_unreal.py`. For `01_bridge_scaled_4.568.ply` onto `02_bridge_manual_aligned_v2.ply` that is roll -3.913514°, pitch 33.039598°, yaw 107.388071°. Do not add or subtract 90° from those numbers.

Check in the editor: from the origin, `moveToPositionAsync(10, 0, -5, 2)` must travel north. If the drone travels east, set the georeference yaw to -90° instead of +90°. Do not put that correction on the bridge.