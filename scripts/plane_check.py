"""Automatic plane-based consistency check between the LiDAR and an aligned reconstruction.

No clicking. It (1) fits the large flat surfaces (floor, walls, ceiling) in both clouds with RANSAC,
(2) pairs planes that point the same way and lie close together, (3) reports the angle and gap
between each pair, and (4) computes room corners from three-plane intersections in both clouds and
reports how far apart each corner pair is.

Needs numpy, scipy.  Does not modify any input.

  python scripts/plane_check.py --lidar-npy lidar_xyz.npy --recon-ply chair_room_aligned_candidate.ply

Limits (stated plainly): pairing planes uses the alignment being tested, so this checks geometric
consistency, not independent ground truth. Planes say little about sideways slides along a wall;
corners say more. Hand-picked check points (docs/CHECKPOINTS.md) stay the primary honest check.
"""
import argparse
import itertools
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


def header_length(path):
    n = 0
    with open(path, "rb") as fh:
        for line in fh:
            n += len(line)
            if line.startswith(b"end_header"):
                return n
    raise ValueError("no PLY header")


def read_aligned_candidate(path, count=6054992):
    """Open3D-written PLY: double xyz, double normals, uchar rgb (51-byte records)."""
    dt = np.dtype([("p", "<f8", 3), ("n", "<f8", 3), ("c", "u1", 3)])
    arr = np.memmap(path, dtype=dt, mode="r", offset=header_length(path), shape=(count,))
    return np.asarray(arr["p"], dtype=float)


def voxel(points, v):
    k = np.floor(points / v).astype(np.int64)
    _, i = np.unique(k, axis=0, return_index=True)
    return points[np.sort(i)]


def fit_plane(points):
    c = points.mean(0)
    n = np.linalg.svd(points - c, full_matrices=False)[2][-1]
    return n, -float(n @ c)


def ransac_planes(P, thr, max_planes=14, min_inliers=1500, iters=2500, seed=0):
    rng = np.random.default_rng(seed)
    left = np.arange(len(P))
    planes = []
    for _ in range(max_planes):
        Q = P[left]
        if len(Q) < min_inliers:
            break
        sub = Q[rng.choice(len(Q), min(25000, len(Q)), replace=False)]
        idx = rng.integers(0, len(Q), (iters, 3))
        a, b, c = Q[idx[:, 0]], Q[idx[:, 1]], Q[idx[:, 2]]
        nrm = np.cross(b - a, c - a)
        length = np.linalg.norm(nrm, axis=1)
        ok = length > 1e-9
        nrm, a = nrm[ok] / length[ok, None], a[ok]
        d = -np.einsum("ij,ij->i", nrm, a)
        scores = (np.abs(sub @ nrm.T + d) < thr).sum(0)
        best = int(np.argmax(scores))
        n, dd = nrm[best], d[best]
        for _ in range(3):                                     # refine on all remaining points
            inl = np.abs(Q @ n + dd) < thr
            if inl.sum() < 10:
                break
            n, dd = fit_plane(Q[inl])
        inl = np.abs(Q @ n + dd) < thr
        if inl.sum() < min_inliers:
            break
        pts = Q[inl]
        planes.append({"n": n, "d": dd, "pts": pts, "count": int(inl.sum()), "centroid": pts.mean(0)})
        left = left[~inl]
    return planes


def orient(n):
    """Consistent sign so that the same physical plane gets the same normal in both clouds when possible."""
    i = int(np.argmax(np.abs(n)))
    return n if n[i] > 0 else -n


def describe(plane):
    n = orient(plane["n"])
    kind = "horizontal" if abs(n[2]) > 0.9 else ("vertical" if abs(n[2]) < 0.2 else "slanted")
    ext = np.ptp(plane["pts"], axis=0)
    return kind, n, ext


def angle_deg(n1, n2):
    return float(np.degrees(np.arccos(np.clip(abs(n1 @ n2), -1, 1))))


def oriented_offset(plane):
    n = orient(plane["n"])
    return float(plane["d"] * (1.0 if plane["n"] @ n > 0 else -1.0))


def merge_duplicates(planes, max_angle=5.0, max_offset=0.15):
    """RANSAC often splits one thick wall or floor into several slabs. Merge near-identical planes."""
    planes = sorted(planes, key=lambda p: -p["count"])
    merged = []
    for pl in planes:
        for m in merged:
            if angle_deg(pl["n"], m["n"]) < max_angle and abs(oriented_offset(pl) - oriented_offset(m)) < max_offset:
                m["pts"] = np.vstack([m["pts"], pl["pts"]])
                break
        else:
            merged.append({**pl, "pts": pl["pts"].copy()})
    for m in merged:
        m["n"], m["d"] = fit_plane(m["pts"])
        m["count"], m["centroid"] = len(m["pts"]), m["pts"].mean(0)
    return sorted(merged, key=lambda p: -p["count"])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--lidar-npy", required=True)
    ap.add_argument("--recon-ply")
    ap.add_argument("--recon-npy")
    ap.add_argument("--voxel", type=float, default=0.04)
    ap.add_argument("--lidar-thr", type=float, default=0.02)
    ap.add_argument("--recon-thr", type=float, default=0.04)
    args = ap.parse_args()

    L = np.load(args.lidar_npy).astype(float)
    R = read_aligned_candidate(args.recon_ply) if args.recon_ply else np.load(args.recon_npy).astype(float)
    lo, hi = np.percentile(L, [0.5, 99.5], axis=0)
    Ld = voxel(L, args.voxel)
    Rd = voxel(R, args.voxel)
    Rd = Rd[np.all((Rd > lo - 0.3) & (Rd < hi + 0.3), axis=1)]
    print(f"LiDAR {len(Ld)} points, reconstruction {len(Rd)} points (after {args.voxel} m voxels and cropping)")

    PL = merge_duplicates(ransac_planes(Ld, args.lidar_thr))
    PR = merge_duplicates(ransac_planes(Rd, args.recon_thr))
    print(f"\nPlanes after merging near-duplicates: LiDAR {len(PL)}, reconstruction {len(PR)}")
    for name, planes in (("LiDAR", PL), ("recon", PR)):
        for i, p in enumerate(planes):
            kind, n, ext = describe(p)
            print(f"  {name} plane {i}: {kind:10s} normal {n.round(3)} points {p['count']:6d} extent {ext.round(2)}")

    pairs = []
    for i, pl in enumerate(PL):
        best, best_gap = None, None
        for j, pr in enumerate(PR):
            ang = angle_deg(pl["n"], pr["n"])
            gap = float((pr["centroid"] - pl["centroid"]) @ pl["n"])
            if ang < 15 and abs(gap) < 0.35 and (best is None or abs(gap) < abs(best_gap)):
                best, best_gap = j, gap
        if best is not None:
            pairs.append((i, best))
    print("\nMatched planes (reconstruction relative to LiDAR):")
    print(f"  {'LiDAR':>5s} {'recon':>5s} {'kind':>10s} {'angle (deg)':>12s} {'gap (cm)':>10s}")
    angles, gaps = [], []
    for i, j in pairs:
        pl, pr = PL[i], PR[j]
        ang = angle_deg(pl["n"], pr["n"])
        n = orient(pl["n"]) * np.sign(pl["n"] @ orient(pl["n"]))
        # mean signed distance of the reconstruction plane's points from the LiDAR plane
        gap = float(np.mean(pr["pts"] @ pl["n"] + pl["d"]))
        kind = describe(pl)[0]
        angles.append(ang)
        gaps.append(abs(gap))
        print(f"  {i:5d} {j:5d} {kind:>10s} {ang:12.2f} {gap * 100:10.1f}")
    if pairs:
        print(f"  mean angle {np.mean(angles):.2f} deg, mean |gap| {np.mean(gaps) * 100:.1f} cm, max |gap| {np.max(gaps) * 100:.1f} cm")

    pair_of = dict(pairs)
    print("\nRoom corners from three-plane intersections (reconstruction corner minus LiDAR corner):")
    tree_l = [cKDTree(p["pts"]) for p in PL]
    out = []
    for trio in itertools.combinations([i for i in pair_of], 3):
        ns = [PL[i]["n"] for i in trio]
        if any(angle_deg(ns[a], ns[b]) < 60 for a, b in ((0, 1), (0, 2), (1, 2))):
            continue
        A = np.array(ns)
        if abs(np.linalg.det(A)) < 0.5:
            continue
        xl = np.linalg.solve(A, -np.array([PL[i]["d"] for i in trio]))
        if not np.all((xl > lo - 1.0) & (xl < hi + 1.0)):
            continue
        if any(tree_l[i].query(xl)[0] > 1.0 for i in trio):
            continue
        Ar = np.array([PR[pair_of[i]]["n"] for i in trio])
        if abs(np.linalg.det(Ar)) < 0.5:
            continue
        xr = np.linalg.solve(Ar, -np.array([PR[pair_of[i]]["d"] for i in trio]))
        out.append((trio, xl, xr))
    if not out:
        print("  no well-conditioned corners found")
    errs = []
    for trio, xl, xr in out:
        e = np.linalg.norm(xr - xl)
        errs.append(e)
        print(f"  planes {trio}: LiDAR corner {xl.round(3)}, recon corner {xr.round(3)}, distance {e * 100:.1f} cm")
    if errs:
        errs = np.array(errs)
        print(f"  {len(errs)} corners: mean {errs.mean() * 100:.1f} cm, median {np.median(errs) * 100:.1f} cm, max {errs.max() * 100:.1f} cm")


if __name__ == "__main__":
    main()
