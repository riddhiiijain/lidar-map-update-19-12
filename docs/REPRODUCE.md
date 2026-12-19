# How to reproduce the results

All commands run from the repo folder. Python 3.10+ recommended. The expected numbers are what we measured on
2026-12-19; small differences (a few millimetres, or a different order of near-tied candidates) can occur on another
machine.

## 0. Setup
```
python -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
```
On macOS, Open3D may need `brew install libusb`. Run `python -m pytest -q` : expect **16 passed**.

## 1. Inputs (not in Git: too large)
Put the team's original files anywhere and pass their paths. See `docs/DATA.md` for what each is and whether it can be shared.
- `Photogrammetry Lab.ply` (LiDAR, 2,899,160 points)
- `chair_room_dense.ply` (OpenMVS reconstruction, 6,054,992 points)
- optional, only for steps 2 and 4: `chair_room_aligned_candidate.ply` (the team's aligned reconstruction)

Check-point pairs and settings are small and ARE in the repo: `data/correspondences/*.json`, `data/config.json`.

## 2. Prepare the inputs
```
python scripts/prepare_inputs.py --lidar "<path>/Photogrammetry Lab.ply" --recon "<path>/chair_room_dense.ply" --aligned "<path>/chair_room_aligned_candidate.ply"
```
Writes `work/lidar_xyz.npy`, `work/chair_room_dense_slim.ply`, `work/recon_original_xyz.npy`, `work/recon_aligned_xyz.npy`.
(Takes about a minute: the OpenMVS file has a variable-length list per point.)

## 3. Baseline: the team's manual six-corner alignment
```
python scripts/reproduce_baseline.py
```
Expect: matches the archived matrix, scale **0.38986**, fit RMSE **0.45894**, leave-one-out RMSE **0.68601**.

## 4. How far is the team's alignment from the LiDAR?
```
python scripts/real_data_check.py --lidar-npy work/lidar_xyz.npy --recon-npy work/recon_aligned_xyz.npy
```
Expect: median distance about **9.3 cm** (packaged) and about **7.7 cm** after point-to-plane ICP.

## 5. Plane check (no clicking)
```
python scripts/plane_check.py --lidar-npy work/lidar_xyz.npy --recon-npy work/recon_aligned_xyz.npy
```
Expect: floor planes agree to about 1-2 cm; one wall family within ~1 degree, the other 2-3 degrees off.

## 6. Automatic alignment (the main result)
```
python scripts/gravity_align_eval.py --lidar work/lidar_xyz.npy --recon work/recon_original_xyz.npy
```
Takes a few minutes. Expect the first line: **scale 0.399**, overlap **0.322**, check errors about **4.9, 5.9, 2.2, 8.4, 24.8 cm** (mean about 9.3 cm).
A near-tied candidate (overlap 0.321) is 40 cm off, so compare the printed lines, not only the first.
Writes `results/gravity_align.json`.
For the documented failed attempt: `python scripts/auto_align_eval.py --lidar ... --recon work/chair_room_dense_slim.ply`
(expect check errors of metres).

## 7. Change detection
```
python scripts/change_detect.py --lidar work/lidar_xyz.npy --recon work/recon_original_xyz.npy --transform results/gravity_align.json
```
Expect 16 clusters; the largest (about 1.4 x 1.4 m, about 1 m tall, at about x 1.96, y 9.07) is the chair, and the
smaller ones along the table edges are moved stools. `--removed` is experimental and gave only false alarms.
Open `results/change/changes_colored.ply` in CloudCompare (flagged points are red).

## 8. Whole-cloud distance numbers
In CloudCompare: apply the matrix in `results/gravity_align.json` ("chosen" -> "transform") to
`work/chair_room_dense_slim.ply` (Edit > Apply transformation), then Tools > Distances > Cloud/Cloud Dist.
Keep only distances 0-1 m. Expect median about **6.2 cm**, 40 % within 5 cm, 60 % within 10 cm, mean about 20.6 cm.

## 9. Picking new check points
See `docs/CHECKPOINTS.md`. Save them as JSON in the same format and edit `check_pairs_used` in `data/config.json`.
