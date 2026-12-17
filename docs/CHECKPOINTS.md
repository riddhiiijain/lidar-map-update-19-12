# Picking independent check points in CloudCompare

Goal: at least 8 landmark pairs, never used to fit the transform, spread over the whole room.

## Rules
- Pick them from a different pass than the fit corners, ideally by a teammate who has not seen the fit points.
- Spread them: different walls, floor and ceiling junctions, both ends of the room, high and low.
- Prefer sharp, unambiguous features: corners where three surfaces meet, door frame corners, table corners, window corners. Avoid points on smooth surfaces or blurry photogrammetry edges.
- Do not pick points near the chair or any area that changed between scans.
- Do not look at the fit result and then choose points that look good.

## Procedure
1. Open the LiDAR cloud and the reconstruction in CloudCompare (v2.14 as used in the original project).
2. Use the point-picking tool (Point list picking) on each cloud, in the same order. Note the point order explicitly.
3. Save the picked coordinates for each cloud, one JSON file per cloud in `data/correspondences/`, named `lidar_check_points.json` and `reconstruction_check_points.json`, using the same format as the six-corner files (`{"point_indices": [...], "coordinates": [[x, y, z], ...]}`).
4. Record the picker's name and date in `docs/`.

## Using them
Apply the transform to be evaluated to the reconstruction check points and measure the distance to the matching LiDAR points: `metrics.check_point_errors(transform, recon_checks, lidar_checks)`. Report mean, max and RMSE. These are the accuracy numbers; the fit-point RMSE is not.

Pick pairs from the same pass in the same order. A swapped pair looks like a large error.
