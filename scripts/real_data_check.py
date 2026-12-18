"""First real-data consistency check of the packaged alignment, plus a point-to-plane ICP refinement.

Reads the submission's PLY files (never modifies them) or two prepared .npy files.
Needs: numpy, scipy.

From PLY files:
  python scripts/real_data_check.py --lidar-ply "Photogrammetry Lab.ply" \
      --combined-ply room_lidar_colmap_combined_candidate.ply
The combined file is LiDAR points first, then the aligned reconstruction (as produced by
merge_point_clouds.py), so the aligned reconstruction is everything after the LiDAR count.

From .npy files (N x 3 arrays):
  python scripts/real_data_check.py --lidar-npy lidar_xyz.npy --recon-npy recon_aligned_xyz.npy

What the numbers mean: distances go from reconstruction points to the nearest LiDAR point. They include
areas the LiDAR never scanned, the added chair and stray points, so the tail is expected to be large.
These are consistency numbers, NOT accuracy. Accuracy needs held-out check points (docs/CHECKPOINTS.md).
"""
import argparse
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from lidar_update import icp, similarity as sim  # noqa: E402


def header_length(path):
    n = 0
    with open(path, "rb") as fh:
        for line in fh:
            n += len(line)
            if line.startswith(b"end_header"):
                return n
    raise ValueError("No PLY header found")


def read_xyz_ply(path, count, xyz_dtype, extra):
    """Read XYZ from a fixed-record binary little-endian PLY (extra = remaining record fields)."""
    fields = [("x", xyz_dtype), ("y", xyz_dtype), ("z", xyz_dtype)] + extra
    data = np.memmap(path, dtype=np.dtype(fields), mode="r", offset=header_length(path), shape=(count,))
    return np.c_[data["x"], data["y"], data["z"]].astype(float)


def voxel_downsample(points, voxel):
    keys = np.floor(points / voxel).astype(np.int64)
    _, idx = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(idx)]


def stats(tree, points, tag):
    d = tree.query(points)[0]
    print(f"{tag:30s} median {np.median(d):.3f}  p75 {np.percentile(d, 75):.3f}  p95 {np.percentile(d, 95):.3f}  "
          f"<5cm {np.mean(d < .05) * 100:.1f}%  <10cm {np.mean(d < .10) * 100:.1f}%  <20cm {np.mean(d < .20) * 100:.1f}%")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--lidar-ply")
    ap.add_argument("--combined-ply")
    ap.add_argument("--lidar-count", type=int, default=2899160)
    ap.add_argument("--combined-count", type=int, default=8954152)
    ap.add_argument("--lidar-npy")
    ap.add_argument("--recon-npy")
    ap.add_argument("--voxel", type=float, default=0.06)
    ap.add_argument("--max-dist", type=float, default=0.30, help="ICP correspondence cut-off (map units)")
    args = ap.parse_args()

    if args.lidar_npy and args.recon_npy:
        lidar = np.load(args.lidar_npy).astype(float)
        recon = np.load(args.recon_npy).astype(float)
    elif args.lidar_ply and args.combined_ply:
        # Photogrammetry Lab.ply: float xyz, uchar rgb, float intensity
        lidar = read_xyz_ply(args.lidar_ply, args.lidar_count, "<f4", [("rgb", "u1", 3), ("i", "<f4")])
        # combined candidate: double xyz, uchar rgb; LiDAR first, aligned reconstruction after it
        both = read_xyz_ply(args.combined_ply, args.combined_count, "<f8", [("rgb", "u1", 3)])
        recon = both[args.lidar_count:]
    else:
        ap.error("give --lidar-ply and --combined-ply, or --lidar-npy and --recon-npy")

    print(f"LiDAR {len(lidar)} points, extent {np.ptp(lidar, 0).round(2)} (x, y, z)")
    print(f"Aligned reconstruction {len(recon)} points, extent {np.ptp(recon, 0).round(2)}")

    ld, rd = voxel_downsample(lidar, args.voxel), voxel_downsample(recon, args.voxel)
    lo, hi = np.percentile(lidar, [0.5, 99.5], axis=0)
    inside = np.all((rd > lo - 0.5) & (rd < hi + 0.5), axis=1)
    rr = rd[inside]
    print(f"After {args.voxel} m voxels: LiDAR {len(ld)}, reconstruction {len(rd)} ({len(rr)} inside the LiDAR region)")

    tree = cKDTree(ld)
    stats(tree, rr, "as packaged (six-corner fit)")
    normals = icp.estimate_normals(ld, k=20)
    res = icp.icp_point_to_plane(rr, ld, normals, max_dist=args.max_dist, max_iter=40)
    m = res["transform"]
    angle = np.degrees(np.arccos(np.clip((np.trace(m[:3, :3]) - 1) / 2, -1, 1)))
    print(f"ICP: {res['iterations']} iterations, converged={res['converged']}, "
          f"inlier ratio {res['inlier_ratio']:.3f}; correction {angle:.2f} deg, shift {m[:3, 3].round(3)}")
    stats(tree, sim.apply(m, rr), "after point-to-plane ICP")

    centre = rr.mean(0)
    print("\nScale sensitivity (scale about the centroid, then ICP). Differences are small: do not read as proof.")
    for s in (0.97, 0.985, 1.0, 1.015, 1.03):
        p = (rr - centre) * s + centre
        r = icp.icp_point_to_plane(p, ld, normals, max_dist=args.max_dist, max_iter=40)
        d = tree.query(sim.apply(r["transform"], p))[0]
        print(f"  x{s:.3f}: median {np.median(d):.3f}  <5cm {np.mean(d < .05) * 100:.1f}%  <10cm {np.mean(d < .10) * 100:.1f}%")


if __name__ == "__main__":
    main()
