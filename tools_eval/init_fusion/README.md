# Init Fusion Offline Evaluator

This tool evaluates an offline candidate-fusion path for BIM initialization without changing the online Hough, Plane, or `/bim/init_pose` flow.

It loads Plane candidates and optional Hough candidates, merges near-duplicate poses with NMS, then verifies every fused candidate against the same BIM geometry:

- `L_map.npz`
- `G_occ.npy` + `G_occ_meta.json`
- `G_dist.npz`
- `outputs123/plane_init/latest/accumulated_points_map.csv` as base-link verifier points, using `local_x/local_y`

The point-to-line ICP verifier is a Python translation of `src/bim_localizer/src/localizer_node.cpp`:

- `max_iter = 10`
- `max_correspondence = 0.50m`
- minimum ICP correspondences = 50

## Run

```bash
python3 tools_eval/init_fusion/scripts/run_init_fusion.py \
  --plane-candidates outputs123/plane_init/latest/candidates.csv \
  --plane-debug-dir outputs123/plane_init/latest \
  --hough-candidates outputs123/hough_init/latest/candidates.csv \
  --bim-data-dir bim_offline/output \
  --output-dir outputs123/init_fusion/init2
```

If `--hough-candidates` does not exist, the evaluator keeps running with Plane candidates only and marks `hough_missing: true` in the summary and report.

`src/bim_pose_hough` can write that optional input when `output.write_candidates` is enabled:

- `outputs123/hough_init/latest/candidates.csv`
- `outputs123/hough_init/latest/summary.yaml`

## Outputs

The output directory contains:

- `fused_candidates.csv`
- `fusion_summary.yaml`
- `fusion_overlay.png`
- `report.md`

`free_space_conflict` is reserved in this first version and is not implemented.
