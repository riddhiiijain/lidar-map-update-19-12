# Findings on the packaged submission (read-only audit)

Source: the team's `Submission_Team_5/data.zip`. Nothing in the submission was modified. Reproduce with `scripts/real_data_check.py`.

## Facts established
| Finding | Evidence |
|---|---|
| LiDAR units are very likely metres | LiDAR extent 16.1 x 16.5 x 2.54; floor at z = 2.23 and top near 4.6 gives a room height of about 2.4 m |
| `Final_Result_Unclipped.ply` and `Final_Results_clipped.ply` are the same file | identical size (124,038,258 bytes) and identical MD5 checksum |
| The final files have 684,951 fewer points than the merge (8,269,201 vs 8,954,152) | PLY headers; the script that removed them is not in the submission |
| The combined candidate is LiDAR first (2,899,160 points), then the aligned reconstruction (6,054,992) | first 1,000 points match the LiDAR file |
| Floors agree vertically | both clouds have their dominant horizontal peak at z = 2.23 m |
| The reconstruction contains far outliers | extent 20.0 x 24.8 x 10.3 m versus the LiDAR's 16.1 x 16.5 x 2.5 m |

## Consistency of the packaged alignment (not accuracy)
Reconstruction points inside the LiDAR region (about 50,000 of 59,000 after 6 cm voxel downsampling), distance to the nearest LiDAR point:

| Alignment | Median | 95th percentile | Within 5 cm | Within 10 cm |
|---|---|---|---|---|
| Packaged six-corner fit | 9.3 cm | 68.4 cm | 30.8% | 51.7% |
| After point-to-plane ICP | 7.7 cm | 53.8 cm | 34.1% | 58.8% |

ICP asked for a rotation correction of 2.65 degrees and a shift of about 7 cm, consistent with the doorway mismatch recorded in the original README.

Scale sensitivity (scale about the centroid, then ICP): median distance 8.4 cm at x0.97, 7.3 cm at x0.985, 7.7 cm at x1.0, 8.9 cm at x1.015, 10.1 cm at x1.03. The best value is near x0.985, but differences near x1.0 are small, so this is a hint to check scale with markers or known dimensions, not a measurement.

## Why these are not accuracy numbers
- Distances run one way and include unscanned areas, the added chair and stray points.
- No held-out check points exist yet (`docs/CHECKPOINTS.md`).
- Downsampled to 6 cm; ICP on a dominant flat floor can slide sideways.

## Still unanswered
1. Where the figure 0.0368 came from.
2. How the 8,269,201-point final files were produced from the merge.
3. Which image set (216 or 259) built the final reconstruction.
4. Whether `register_room.py` was ever run on the real room.

## Aligned file is not the archived transform (checked 18 Dec)
`chair_room_aligned_candidate.ply` equals an exact similarity transform of `chair_room_dense.ply` (200,000 matched points, zero residual), but with scale 0.3997 and a rotation 4.6 degrees different from `six_corner_transform.txt` (scale 0.3899). The delivered alignment therefore came from an undocumented fit. Not yet verified: whether the combined candidate and the "final" files used the same transform as this aligned file.

## Automatic plane-based check (`scripts/plane_check.py`, run 19 Dec)
Planes were fitted automatically (RANSAC, near-duplicates merged) in the LiDAR and in the aligned reconstruction, then paired. This tests geometric consistency, not independent ground truth; pairing uses the alignment being tested.

| Check | Result |
|---|---|
| Floor height | matched floor planes agree to about 1 to 2 cm, normals within about 1 degree |
| Wall direction (about the vertical axis) | one wall family agrees within about 1 degree, the other differs by about 2 to 3 degrees |
| Angle between the two wall families | about 90.4 degrees in the LiDAR, about 89 degrees in the reconstruction |
| Room corner positions (horizontal) | about 34 cm apart at one corner, about 11 cm at the other |

Reading: the vertical alignment is good, the horizontal error varies across the room, and the reconstruction's walls are not exactly perpendicular (a photogrammetric distortion a rigid or similarity transform cannot remove). A rotation of about 3 degrees seen from 10 m away is about 50 cm, which is why the corners are worse than the 9 cm median cloud distance. Fitted planes on the sparse reconstruction walls are noisy, so treat the corner numbers as plus or minus 5 to 10 cm and confirm by eye. Hand-picked check points remain the primary honest check.

## 2026-12-19: check points, automatic alignment, change detection

**Check points.** 5 usable landmark pairs (#0-#3, #6; #4 and #5 excluded at the user's request, possible mispicks
or real local error, not verified; LiDAR #7, #8 have no valid reconstruction partner). Reconstruction picks are on
`chair_room_aligned_candidate.ply`. Team alignment errors: 4.7, 6.4, 3.0, 7.4, 2.2 cm (mean 4.7). On all 7 pairs:
mean 17.3, median 6.4, max 64.6 cm. #0-#3 lie within ~7 cm of the six fit corners, so they are weak evidence.
See `results/check_point_results.json`.

**Automatic alignment, attempt 1 (Open3D FPFH + RANSAC + ICP, `scripts/auto_align_eval.py`): failed.** Check errors
5-12 m at every scale (0.33-0.46). Fit scores (fitness 0.18-0.31, inlier RMSE ~6 cm) cannot tell a right
placement from a wrong one in a mostly planar room.

**Attempt 2 (gravity-constrained search, `src/lidar_update/gravity_search.py`, `scripts/gravity_align_eval.py`):**
"up" from the reconstruction's plane normals, top-down FFT correlation over scale/yaw/shift, then a 1 % scale
scan with ICP, chosen by overlap with the LiDAR (not by check points). Real run: scale 0.399, check errors
4.9, 5.9, 2.2, 8.4, 24.8 cm (mean 9.3). Candidates with practically the same overlap (0.321 vs 0.322) had 40 cm
errors: the ranking is fragile. The far wall edge (#6) is the weak spot (~25 cm; consistent with the plane check).

**Whole-cloud distance to LiDAR (points within 1 m):** automatic median 6.2 cm, 40 % within 5 cm, 60 % within 10 cm,
mean 20.6 cm (CloudCompare agrees). Team packaged alignment: median 9.2 cm, 37 % / 53 %, mean 24.5 cm. The automatic
one fits the whole room slightly better; the manual one is better at the picked landmarks.

**Verdict.** Good enough to detect a ~40-50 cm object; not yet a publishable benchmark (one room, 5 pairs).

**Change detection (`scripts/change_detect.py`), sandbox test on the reconstruction put back into its original frame:**
16 compact clusters. Cluster #0 (1.4 x 1.4 m, ~1 m tall, 1.7 M points) is an isolated blob at about (1.96, 9.07) in
the middle of the table ring, consistent with the chair. Clusters #1-#7 are strips along table edges (tops ~0.5-0.6 m
above floor), more likely table-top alignment mismatch or objects on tables than new objects. Not yet confirmed
against the real chair position. Figure: `results/changes_map_sandbox.png`.

**Correction, confirmed by the user (2026-12-19, by knowledge of the scene, not yet measured):** cluster #0 is the
chair, and clusters #1-#7 (strips along the table edges, tops ~0.5-0.6 m) are stools that were moved between the
LiDAR scan and the new photos. My earlier reading of them as probable alignment mismatch was wrong. So on this
scene the detector found the added chair and the moved stools. This is a qualitative match; no precision/recall
has been measured yet (needs a written list of what truly changed, and the "removed" direction: stools'
old positions should show up as LiDAR points missing from the reconstruction).

**Removed-object detection (LiDAR points missing from the new scan).** First version: 26 clusters, but the user
reports that all except two (stools that used to stand on opposite sides of the table) are places the photos never
covered. Fix: count a LiDAR cluster as removed only if the new reconstruction shows the floor there
(>= 500 floor points per m2; `--min-floor-density`). Floor density separated the groups cleanly: 0 to ~50 per m2 for
the photo-missed clusters, 1,000 to 5,000 per m2 for the survivors. 4 of 26 survive: (0.77, 6.44) and (3.19, 11.68),
which are the two stool spots per the user (2 of 2 found), plus (-2.15, 6.64) (16 x 27 cm, near the room outline) and
(4.35, 10.45) (53 x 42 cm), which are unresolved and may be false alarms. Precision 2/4 on this one scene (from 2/26
without the floor rule). CAUTION: the threshold was chosen after seeing the user's labels, though the gap between the
groups is large; verify on another scene before relying on it. Removed-direction objects have a bottom 0.6-0.8 m above
the floor because the stools' thin legs are not captured; only seat level shows.

**Status of the removed-object result (2026-12-19, later): UNCONFIRMED.** The user is not sure which, if any, of the
removed-direction clusters are real. Treat "2 of 2 stool spots found" above as a hypothesis, not a result, until the
four clusters ((0.77, 6.44), (3.19, 11.68), (-2.15, 6.64), (4.35, 10.45)) are checked against the LiDAR and the photos.
The ADDED-direction result (chair + moved stools) was confirmed by the user and stands.

**Removed-object detection: NEGATIVE result on this scene (user-checked 2026-12-19).** The user inspected all four
clusters that survived the floor-visibility rule and none is a real removal: they are places the photos did not
capture. So 0 of 4 are correct after the rule (and 0 of 26 before it); the earlier "2 of 2 stool spots" claim is
retracted. This scene probably contains no true removed objects, so this is not a measured miss rate either; it is
only a measured false-alarm count (4 false alarms, 0 true detections). The surviving clusters have bottoms
0.6-0.8 m above the floor, i.e. at table-top level: the floor is visible beneath but the photos did not capture
objects at that height. Floor visibility is therefore not enough to establish coverage at table height. A better
coverage test would check that the reconstruction has any points at the SAME height band around the cluster.
Do not report removed-object detection as working.
