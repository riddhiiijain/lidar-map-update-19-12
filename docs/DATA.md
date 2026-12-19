# Data

Large files are not in Git (see `.gitignore`). Where they come from:

| File | What | Size | Source |
|---|---|---|---|
| `Photogrammetry Lab.ply` | LiDAR map of the lab (xyz, rgb, intensity) | 2,899,160 points | CEC201 Team HP / Team_5 submission, `data.zip` |
| `chair_room_dense.ply` | OpenMVS dense reconstruction from phone photos (xyz, rgb, normals, per-point view lists) | 6,054,992 points, about 400 MB | same submission |
| `chair_room_aligned_candidate.ply` | the team's aligned reconstruction (Open3D-written) | about 308 MB | made by the team; optional here |
| COLMAP/OpenMVS outputs, camera images | inputs to the reconstruction | multi-GB | team archive (`Codebase_Team_5`); not needed to reproduce the results here |

Units are metres (LiDAR extent about 16.1 x 16.5 x 2.5 m; floor at about z = 2.23).

## Sharing
These files are the team's coursework data. Before publishing the repo, check with your teammates and instructor
whether the data may be shared. If not, publish the code, tests, docs and the small JSON files only, and write
"data available on request" in the README. Nothing in the repo itself contains point-cloud data except
`results/change/` outputs, which are git-ignored.

## Small data that IS in the repo
- `data/correspondences/*_six_corners.json`: the team's six corner pairs (fit points).
- `data/correspondences/*_check_points.json`: 9 LiDAR and 7 reconstruction picks (CloudCompare, 2026-12-19); only pairs 0-3 and 6 are used.
- `data/config.json`: the fitted original-to-aligned matrix and the check pairs used.
- `reference/six_corner_transform.txt`: the team's archived alignment.
