"""Automatic alignment WITHOUT hand-picked points, scored on held-out check points.

Pipeline (src/lidar_update/gravity_search.py): find the reconstruction's "up" from its big planes ->
search scale / yaw / shift with top-down FFT correlation -> for the best few, scan scale in 1% steps with
ICP -> choose by overlap with the LiDAR (inlier fraction within 5 cm). The check points are used ONLY to
report errors afterwards, never to choose.

  python scripts/gravity_align_eval.py --lidar "../Submission_Team_5 2/data/Photogrammetry Lab.ply" \
         --recon work/chair_room_dense_slim.ply

Inputs may be .ply (needs open3d) or .npy (N x 3). Inputs are never modified.
Output: results/gravity_align.json.  Takes several minutes.
"""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from lidar_update import gravity_search as g  # noqa: E402
import plane_check as pc  # noqa: E402



sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
from lidar_update import config as _config  # noqa: E402

_CFG = _config.load()
M = _CFG["original_to_aligned"]           # original reconstruction -> team's aligned file (data/config.json)
USED_PAIRS = _CFG["check_pairs_used"]     # check-point pairs kept for scoring (data/config.json)


def load_xyz(path):
    if not Path(path).is_file():
        raise SystemExit(f"File not found: {path}")
    if str(path).endswith(".npy"):
        return np.load(path).astype(float)
    import open3d as o3d
    p = np.asarray(o3d.io.read_point_cloud(str(path)).points, dtype=float)
    if len(p) == 0:
        raise SystemExit(f"No points read from {path}")
    return p


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--lidar", required=True)
    ap.add_argument("--recon", required=True)
    ap.add_argument("--min-scale", type=float, default=0.34)
    ap.add_argument("--max-scale", type=float, default=0.46)
    ap.add_argument("--scale-steps", type=int, default=7)
    ap.add_argument("--plane-thr", type=float, default=0.1, help="plane tolerance in reconstruction units")
    ap.add_argument("--out", default="results/gravity_align.json")
    a = ap.parse_args()

    rng = np.random.default_rng(0)
    L = load_xyz(a.lidar)
    R = load_xyz(a.recon)
    lo, hi = np.percentile(R, [1, 99], axis=0)
    R = R[np.all((R > lo - 0.5) & (R < hi + 0.5), axis=1)]
    Ls = L[rng.choice(len(L), min(300000, len(L)), replace=False)]
    Rs = R[rng.choice(len(R), min(300000, len(R)), replace=False)]
    t0 = time.time()
    planes = pc.merge_duplicates(pc.ransac_planes(pc.voxel(Rs, 0.1 * (a.plane_thr / 0.1)), a.plane_thr), max_offset=4 * a.plane_thr)
    ups = g.up_candidates([p["n"] for p in planes[:8]])
    print(f"{len(planes)} planes -> {len(ups)} 'up' hypotheses")
    found = g.search(Ls, Rs, ups, np.linspace(a.min_scale, a.max_scale, a.scale_steps), yaw_step_deg=5, top_k=60, verbose=True)
    cands = g.distinct(found, 6)
    print(f"search done; refining {len(cands)} candidates with ICP (1-3 minutes)", flush=True)
    refined = []
    for i, h in enumerate(cands, 1):
        refined.append(g.refine_scale(Ls, Rs, h))
        print(f"  refined {i}/{len(cands)}", flush=True)
    ranked = sorted(refined, key=lambda r: -r["inlier_frac"])

    corr = Path("data/correspondences")
    Lc = np.array(json.load(open(corr / "lidar_check_points.json"))["coordinates"])[USED_PAIRS]
    Ra = np.array(json.load(open(corr / "reconstruction_check_points.json"))["coordinates"])[USED_PAIRS]
    Ro = (np.linalg.inv(M) @ np.c_[Ra, np.ones(len(Ra))].T).T[:, :3]
    out = []
    for r in ranked:
        T = r["T"]
        err = np.linalg.norm((T[:3, :3] @ Ro.T).T + T[:3, 3] - Lc, axis=1) * 100
        out.append(dict(scale=r["scale"], inlier_frac=r["inlier_frac"], median_to_lidar_cm=r["median_cm"],
                        check_errors_cm=err.round(1).tolist(), check_mean_cm=float(err.mean()),
                        check_max_cm=float(err.max()), transform=T.tolist()))
        print(f"scale {r['scale']:.3f}  overlap {r['inlier_frac']:.3f}  median to LiDAR {r['median_cm']:.1f} cm   "
              f"check errors {err.round(1).tolist()} cm (mean {err.mean():.1f})")
    print(f"\nChosen by overlap (not by check points): first line above.  {time.time() - t0:.0f} s")
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    json.dump({"chosen": out[0], "all": out, "pairs_used": USED_PAIRS}, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
