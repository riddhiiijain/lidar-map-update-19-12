# LiDAR map update from phone photos

Can a few phone photos update an old LiDAR map? This project takes a LiDAR scan of a lab and a 3D reconstruction
built from phone photos taken later, **aligns the two automatically** (no hand-picked corners), and **finds what
changed**: here, an added chair and moved stools.

It started as a team demo for CEC201 (Team HP) in which a chair was added to the LiDAR map by hand. This repo turns that
into a measured, reproducible pipeline. It implements and benchmarks known methods; it does not claim a new
registration method.

![Change map: red is new in the photo reconstruction, grey is the LiDAR floor plan](results/change/changes_map.png)

*Top-down map in LiDAR coordinates (metres). Red: present in the new photo reconstruction but absent from the LiDAR.
The large blob in the middle of the table ring is the chair; the strips along the table edges are moved stools.*

## Headline results (one room, one scan)

| Part | Result |
|---|---|
| Automatic alignment | scale 0.399 recovered with no manual input; median distance to the LiDAR **6.2 cm** over the room (the team's manual alignment: 9.2 cm) |
| Alignment at 5 hand-picked landmarks | mean **9.3 cm**, worst 24.8 cm at one wall edge (manual alignment: 4.7 cm mean) |
| Added objects | chair and moved stools found, confirmed by the team |
| Removed objects | **did not work**: every flagged spot was a place the photos had missed (experimental, off by default) |

Honest limits: one room; only 5 check pairs, from about three places in the room; the ranking between near-identical
candidate alignments is fragile (one with almost the same score was 40 cm off); changes smaller than about 20-25 cm
cannot be told apart from alignment error. Details: [`docs/RESULTS.md`](docs/RESULTS.md) and the full log
[`docs/FINDINGS.md`](docs/FINDINGS.md), including what failed (generic feature matching put the cloud metres away).

## How it works

1. Find "up" in the reconstruction from its largest flat surfaces (the LiDAR already has z up).
2. Search scale, turn angle and shift on a top-down picture of the walls (FFT correlation), then refine each
   candidate with ICP and a 1 % scale scan. Choose by overlap with the LiDAR, never by the check points.
3. Compare the aligned reconstruction with the LiDAR. Points more than 25 cm away, above the floor and away from the
   room outline are grouped into compact clusters.

## Quick start

```sh
python3 -m venv .venv && source .venv/bin/activate
python -m pip install -r requirements.txt
python -m pytest -q                      # 16 tests
python scripts/reproduce_baseline.py     # the team's manual baseline, from files in this repo
```

The large input files are not in Git; **[`docs/REPRODUCE.md`](docs/REPRODUCE.md)** lists every command in order with
the numbers to expect, and [`docs/DATA.md`](docs/DATA.md) says where the data comes from.

## What is where

```
src/lidar_update/   similarity.py (Kabsch/Umeyama), icp.py, metrics.py, gravity_search.py (automatic alignment),
                    plyio.py (PLY reader), config.py            - all tested or exercised by the scripts
scripts/            prepare_inputs.py, gravity_align_eval.py (main result), change_detect.py, reproduce_baseline.py,
                    real_data_check.py, plane_check.py, corner_candidates.py, compare_icp_*.py,
                    auto_align_eval.py (the documented failed attempt)
tests/              unit tests (synthetic data, PLY reader, config)
data/               small inputs: six-corner pairs, check-point pairs, config.json
docs/               REPRODUCE, DATA, RESULTS, FINDINGS, METRICS, CHECKPOINTS, SCRIPTS
results/            small generated outputs (alignment, check-point errors, change clusters, change map)
src/registration/, src/merging/, dashboard/   the team's original code, kept as it was
```

## Team and data

This was a team project; fill in who did what before sharing. The point clouds, photos and COLMAP/OpenMVS outputs
are the team's coursework data and are **not** included. Confirm with the team and instructor before publishing code
or data: the course restricts public release of campus data.

## Next steps that would change the conclusions

More rooms or scans; 10 or more check pairs spread over the room; a written list of true changes per scene to score
precision and recall; a better test for "removed" objects; a comparison with an existing tool.
