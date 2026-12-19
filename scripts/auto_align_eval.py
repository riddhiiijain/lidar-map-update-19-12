"""Automatic alignment (scale sweep + FPFH/RANSAC + point-to-plane ICP) scored on held-out check points.

NO manual corner picking is used to find the transform. The picked check points are used only to
score the result. Needs Open3D (run on your Mac). UNTESTED by the author on real data until you run it.

  python scripts/auto_align_eval.py --lidar "Photogrammetry Lab.ply" --recon work/chair_room_dense_slim.ply

Both inputs are read, never modified. Output: results/auto_align.json (transform + errors).
Units: metres (LiDAR). The reconstruction starts at arbitrary scale, so scales are swept.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
import open3d as o3d

reg = o3d.pipelines.registration
# original-reconstruction -> aligned-candidate transform (docs/FINDINGS.md); maps picks on the aligned
# file back into the original reconstruction frame so they can score any new alignment.


sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
from lidar_update import config as _config  # noqa: E402

_CFG = _config.load()
M = _CFG["original_to_aligned"]           # original reconstruction -> team's aligned file (data/config.json)
USED_PAIRS = _CFG["check_pairs_used"]     # check-point pairs kept for scoring (data/config.json)


def prep(pcd, voxel):
    d = pcd.voxel_down_sample(voxel)
    d.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=2 * voxel, max_nn=30))
    f = reg.compute_fpfh_feature(d, o3d.geometry.KDTreeSearchParamHybrid(radius=5 * voxel, max_nn=100))
    return d, f


def check_errors(T_total, recon_checks_orig, lidar_checks):
    p = (T_total[:3, :3] @ recon_checks_orig.T).T + T_total[:3, 3]
    return np.linalg.norm(p - lidar_checks, axis=1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--lidar", required=True)
    ap.add_argument("--recon", required=True)
    ap.add_argument("--min-scale", type=float, default=0.33)
    ap.add_argument("--max-scale", type=float, default=0.46)
    ap.add_argument("--steps", type=int, default=7)
    ap.add_argument("--voxel", type=float, default=0.10)
    ap.add_argument("--out", default="results/auto_align.json")
    a = ap.parse_args()

    corr = Path("data/correspondences")
    Lc = np.array(json.load(open(corr / "lidar_check_points.json"))["coordinates"])[USED_PAIRS]
    Ra = np.array(json.load(open(corr / "reconstruction_check_points.json"))["coordinates"])[USED_PAIRS]
    Ro = (np.linalg.inv(M) @ np.c_[Ra, np.ones(len(Ra))].T).T[:, :3]      # picks in original recon frame

    for f in (a.lidar, a.recon):
        if not Path(f).is_file():
            raise SystemExit(f"File not found: {f}")
    L = o3d.io.read_point_cloud(a.lidar)
    R = o3d.io.read_point_cloud(a.recon)
    pts = np.asarray(R.points)
    lo, hi = np.percentile(pts, [1, 99], axis=0)                           # drop far outliers
    R = R.crop(o3d.geometry.AxisAlignedBoundingBox(lo - 0.5, hi + 0.5))
    Ld, Lf = prep(L, a.voxel)
    results = []
    for s in np.linspace(a.min_scale, a.max_scale, a.steps):
        S = np.diag([s, s, s, 1.0])
        Rs = o3d.geometry.PointCloud(R).transform(S)
        Rd, Rf = prep(Rs, a.voxel)
        best = None
        for seed in range(3):
            o3d.utility.random.seed(seed)
            g = reg.registration_ransac_based_on_feature_matching(
                Rd, Ld, Rf, Lf, True, a.voxel * 1.5,
                reg.TransformationEstimationPointToPoint(False), 3,
                [reg.CorrespondenceCheckerBasedOnEdgeLength(0.9),
                 reg.CorrespondenceCheckerBasedOnDistance(a.voxel * 1.5)],
                reg.RANSACConvergenceCriteria(200000, 0.999))
            icp = reg.registration_icp(Rd, Ld, a.voxel * 1.0, g.transformation,
                                       reg.TransformationEstimationPointToPlane())
            if best is None or icp.fitness > best.fitness:
                best = icp
        T = best.transformation @ S
        err = check_errors(T, Ro, Lc) * 100
        results.append(dict(scale=float(s), fitness=float(best.fitness), icp_rmse_m=float(best.inlier_rmse),
                            check_errors_cm=err.round(1).tolist(), mean_cm=float(err.mean()),
                            max_cm=float(err.max()), transform=T.tolist()))
        print(f"scale {s:.3f}: fitness {best.fitness:.3f}  inlier rmse {best.inlier_rmse * 100:.1f} cm   "
              f"check mean {err.mean():.1f} cm max {err.max():.1f} cm")
    chosen = max(results, key=lambda r: r["fitness"])                      # chosen WITHOUT looking at check points
    print(f"\nChosen by fitness (not by check points): scale {chosen['scale']:.3f}, "
          f"check errors {chosen['check_errors_cm']} cm")
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    json.dump({"chosen": chosen, "all": results, "pairs_used": USED_PAIRS}, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
