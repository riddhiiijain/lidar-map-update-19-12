"""List room-corner landmark candidates found automatically in both clouds.

For each (horizontal plane, wall, wall) triple it intersects the three planes in the LiDAR and in the
aligned reconstruction, keeps corners that have real points nearby in both clouds, merges duplicates,
and writes a CSV. The point of the list: you know WHERE to look in CloudCompare (LiDAR coordinates)
and what the reconstruction says about the same corner.

  python scripts/corner_candidates.py --lidar-npy work/lidar_xyz.npy --recon-npy work/recon_aligned_xyz.npy \
      --out results/corner_candidates.csv

Plane pairing uses the alignment under test, so offsets here are consistency, not ground truth.
"""
import argparse
import csv
import itertools
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).parent))
from plane_check import (angle_deg, describe, merge_duplicates, ransac_planes, voxel)  # noqa: E402


sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
from lidar_update import config as _config  # noqa: E402

_CFG = _config.load()
M = _CFG["original_to_aligned"]           # original reconstruction -> team's aligned file (data/config.json)
USED_PAIRS = _CFG["check_pairs_used"]     # check-point pairs kept for scoring (data/config.json)
Minv = np.linalg.inv(M)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--lidar-npy", required=True)
    ap.add_argument("--recon-npy", required=True)
    ap.add_argument("--out", default="results/corner_candidates.csv")
    ap.add_argument("--voxel", type=float, default=0.04)
    a = ap.parse_args()

    L = np.load(a.lidar_npy).astype(float)
    R = np.load(a.recon_npy).astype(float)
    lo, hi = np.percentile(L, [0.5, 99.5], axis=0)
    Ld, Rd = voxel(L, a.voxel), voxel(R, a.voxel)
    Rd = Rd[np.all((Rd > lo - 0.3) & (Rd < hi + 0.3), axis=1)]
    PL = merge_duplicates(ransac_planes(Ld, 0.02))
    PR = merge_duplicates(ransac_planes(Rd, 0.04))
    tl, tr = cKDTree(Ld), cKDTree(Rd)

    pair = {}
    for i, pl in enumerate(PL):
        best = None
        for j, pr in enumerate(PR):
            gap = float((pr["centroid"] - pl["centroid"]) @ pl["n"])
            if angle_deg(pl["n"], pr["n"]) < 15 and abs(gap) < 0.35 and (best is None or abs(gap) < best[1]):
                best = (j, abs(gap))
        if best:
            pair[i] = best[0]
    kinds = {i: describe(PL[i])[0] for i in pair}
    hor = [i for i in pair if kinds[i] == "horizontal"]
    ver = [i for i in pair if kinds[i] == "vertical"]
    rows = []
    for h in hor:
        for v1, v2 in itertools.combinations(ver, 2):
            if not 75 < angle_deg(PL[v1]["n"], PL[v2]["n"]) < 105:
                continue
            trio = (h, v1, v2)
            A = np.array([PL[i]["n"] for i in trio])
            Ar = np.array([PR[pair[i]]["n"] for i in trio])
            xl = np.linalg.solve(A, -np.array([PL[i]["d"] for i in trio]))
            xr = np.linalg.solve(Ar, -np.array([PR[pair[i]]["d"] for i in trio]))
            if not np.all((xl > lo - 0.5) & (xl < hi + 0.5)):
                continue
            dl, dr = tl.query(xl)[0], tr.query(xr)[0]
            n_near = len(tl.query_ball_point(xl, 0.3))
            if dl > 0.25 or dr > 0.4:        # no real points at the corner -> extrapolated, skip
                continue
            xo = (Minv @ np.append(xr, 1))[:3]
            rows.append(dict(kind="floor" if PL[h]["centroid"][2] < np.median(L[:, 2]) else "ceiling/high",
                             lidar=xl, recon_aligned=xr, recon_original=xo,
                             offset_cm=np.linalg.norm(xr - xl) * 100,
                             horiz_offset_cm=np.linalg.norm((xr - xl)[:2]) * 100,
                             lidar_gap_cm=dl * 100, recon_gap_cm=dr * 100, near=n_near,
                             min_plane_pts=min(PL[i]["count"] for i in trio)))
    rows.sort(key=lambda r: -r["min_plane_pts"])
    kept = []
    for r in rows:                          # merge near-duplicates (same corner from split planes)
        if all(np.linalg.norm(r["lidar"] - k["lidar"]) > 0.4 for k in kept):
            kept.append(r)
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    with open(a.out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["id", "kind", "lidar_x", "lidar_y", "lidar_z", "recon_aligned_x", "recon_aligned_y",
                    "recon_aligned_z", "recon_original_x", "recon_original_y", "recon_original_z",
                    "offset_cm", "horiz_offset_cm", "lidar_gap_cm", "recon_gap_cm", "lidar_pts_within_30cm"])
        for k, r in enumerate(kept):
            w.writerow([k, r["kind"], *r["lidar"].round(3), *r["recon_aligned"].round(3),
                        *r["recon_original"].round(3), round(r["offset_cm"], 1), round(r["horiz_offset_cm"], 1),
                        round(r["lidar_gap_cm"], 1), round(r["recon_gap_cm"], 1), r["near"]])
    print(f"{len(kept)} candidate corners -> {a.out}")
    for k, r in enumerate(kept):
        print(f"#{k} {r['kind']:12s} LiDAR {r['lidar'].round(2)}  recon(aligned) {r['recon_aligned'].round(2)}  "
              f"offset {r['offset_cm']:.0f} cm (horizontal {r['horiz_offset_cm']:.0f})  pts-near {r['near']}")


if __name__ == "__main__":
    main()
