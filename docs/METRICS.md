# Ground truth and metrics (Step 2) — decided before building the pipeline

Do not change these after seeing results. Changing definitions after the fact flatters the numbers.

## Why the old RMSE is not accuracy
Every RMSE in the original project (2, 4 and 6 points) was computed at the points that determined the transform. A transform with 6 free-ish parameters can fit 6 points well and still be wrong elsewhere. Accuracy must be measured at points the fit never saw.

## Ground truth
A trusted reference alignment, in order of preference:
1. Physical targets with surveyed positions (printed markers, taped crosses) visible in both datasets.
2. Many carefully chosen landmark pairs (door corners, table corners, wall junctions), picked by a person who did not pick the fitting points, spread over the whole room.
3. For synthetic tests only: a known applied transform.

## Two disjoint sets of landmarks
- Fit set: used to compute the transform (e.g. the existing six corners).
- Check set: at least 8 landmarks, spread over the room (different walls, heights, corners), never used in any fit, tuning or threshold choice.
See `docs/CHECKPOINTS.md` for how to pick them.

## Metrics
| Metric | Definition |
|---|---|
| Rotation error | Angle of R_estᵀ R_true, degrees |
| Translation error | Distance between translations, map units |
| Scale error | 100 (s_est − s_true)/s_true, percent |
| Check-point error | Distance at each held-out landmark after alignment; report mean, max and RMSE |
| Cloud-to-cloud | Nearest-neighbour distance, source to target; mean, median, 95th percentile |
| Inlier ratio | Fraction of points within a fixed threshold |
| Runtime | Wall-clock seconds |
| Success | Rotation < 2° AND translation < 0.05 (5 cm if units are metres). Only valid when a trusted true transform exists. |

Real scenes seldom have a perfect true transform, so on real data the check-point error and cloud-to-cloud distances are the primary numbers, and success is defined on check-point error (for example: every check point within a stated tolerance).

## Units
LiDAR coordinates are very likely metres: the scan is 2.54 m tall with the floor at z = 2.23 (see `docs/FINDINGS.md`). Confirm with one measured object (door height, desk length) before quoting centimetre-level claims.

## Current baseline (manual six-corner method)
Scale 0.3899; fitting RMSE 0.459; leave-one-out RMSE 0.686 (see `results/baseline_metrics.json`). No held-out check-point error exists yet.
