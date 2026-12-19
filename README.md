# LiDAR map update from phone photogrammetry

Goal: turn a manual "add a chair to a LiDAR map" demo (CEC201, Team HP) into a measured, reproducible pipeline: automatic registration of a photogrammetry cloud to a LiDAR map, with scale recovery, change detection and honest evaluation.

Framing: this work implements and benchmarks known methods. It does not claim a new registration method.

## Current status (Step 0 audit complete)

Baseline from the team's packaged six-corner transform, recomputed by `scripts/reproduce_baseline.py` (units are LiDAR coordinate units, very likely metres):

| Quantity | Value |
|---|---|
| Scale (reconstruction to LiDAR) | 0.3899 |
| Six-point fitting RMSE | 0.459 |
| Leave-one-out RMSE (fit on 5, predict the 6th) | 0.686 |

The fitting error is measured at the points that determined the transform, so it is optimistic. The leave-one-out error is the first independent estimate. Earlier figures (for example 0.0368) are not supported by any packaged file and are not used here.

## Layout

```
src/lidar_update/similarity.py   Umeyama/Kabsch transform and fit/leave-one-out errors (tested)
src/lidar_update/icp.py          point-to-point and point-to-plane ICP (tested)
src/lidar_update/metrics.py      rotation/translation/scale error, check points, cloud-to-cloud
src/registration/                align_six_corners.py (portable), register_room.py (original)
src/merging/                     merge_point_clouds.py (original)
scripts/reproduce_baseline.py    reproduces and measures the manual baseline
scripts/compare_icp_open3d.py    compares our ICP with Open3D's (run on your machine)
scripts/real_data_check.py       consistency check of the packaged alignment on the real clouds
scripts/plane_check.py           automatic plane and corner consistency check
tests/                           unit tests on synthetic data
docs/SCRIPTS.md                  what each script does, and open questions
docs/METRICS.md                  ground truth and metrics, fixed in advance
docs/CHECKPOINTS.md              how to pick independent check points
docs/FINDINGS.md                 what the real data shows so far
data/correspondences/            the six-point JSON files (small)
reference/                       the archived transform matrix
results/                         generated metrics
dashboard/                       original browser viewer
```

Large files (PLY clouds, photos, COLMAP/OpenMVS output) are not stored here; see `.gitignore`. Keep the original submission archives unchanged.

## Setup

```sh
python3 -m venv .venv && source .venv/bin/activate
python -m pip install numpy scipy pytest open3d
python -m pip freeze > requirements-used.txt
```

## Run

```sh
python -m pytest -q
python scripts/reproduce_baseline.py
```

## Progress

- Step 0 audit: done.
- Step 1: Kabsch/Umeyama, point-to-point and point-to-plane ICP written; 13 unit tests pass on synthetic data. Comparison with Open3D: run `python scripts/compare_icp_open3d.py` (not yet run).
- Step 3 (started): real-data check done; packaged alignment median 9.3 cm to the LiDAR, 7.7 cm after ICP (consistency, not accuracy). See `docs/FINDINGS.md`.
- Step 2: metrics fixed in `docs/METRICS.md`; independent check points still to be picked (`docs/CHECKPOINTS.md`).

## Roadmap

1. Rebuild the basics and tests (this repo): Kabsch, Umeyama, point-to-point ICP.
2. Define ground truth: independent check points never used in a fit, and fixed metrics.
3. Automatic pipeline: preprocessing, scale recovery (markers / Umeyama / TEASER++), FPFH + RANSAC, point-to-plane ICP.
4. Change detection with a noise-aware level of detection.
5. More scenes and a published baseline (Colmap-PCD).
6. Ablations (frames 28 / 72 / 144 / 216, voxel size, scale method).
7. Write-up and one-command demo.

## Team and data

This was a team project. Fill in who did what before sharing, and confirm with the team and instructor before publishing code or data; the course restricts public release of campus data.

## Results
See `docs/RESULTS.md` for the one-page summary and `docs/FINDINGS.md` for the detailed log. Removed-object detection is experimental and off by default (`--removed`); it gave only false alarms on the test scene.

## Reproduce
See `docs/REPRODUCE.md` (commands in order, with the numbers to expect) and `docs/DATA.md` (where the data comes from, and sharing).
