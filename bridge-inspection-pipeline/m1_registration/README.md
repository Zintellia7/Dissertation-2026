# M1 Registration

Inputs:
- `data.ply_path`
- `data.cesium_ref_mesh` (converted `.ply` recommended)

Outputs:
- `outputs/transform_matrix.npy`
- `outputs/registration_metrics.json`

Run:

```bash
python m1_registration/run.py --config config.yaml
```
