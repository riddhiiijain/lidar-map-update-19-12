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
