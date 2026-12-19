"""Find what is NEW in the reconstruction compared with the old LiDAR map (e.g. the chair).

Needs an alignment (results/gravity_align.json from gravity_align_eval.py) that maps the reconstruction
into the LiDAR frame. Then:
  1. distance from every reconstruction point to the nearest LiDAR point;
  2. keep points that are far (> --threshold), above the floor, below the ceiling and well inside the
     room (alignment is least reliable near wall edges: ~25 cm shifts were measured there);
  3. group them into compact clusters (connected voxels) and report size, position and height.
Writes a CSV, a colour-coded PLY for CloudCompare (flagged = red) and a top-down PNG.

  python scripts/change_detect.py --lidar "../Submission_Team_5 2/data/Photogrammetry Lab.ply" \
      --recon work/chair_room_dense_slim.ply --transform results/gravity_align.json

Threshold guidance: alignment median error ~6 cm and ~25 cm at the worst place, so 0.25 m default.
Finds ADDED things (red; new scan only). With --removed (experimental, unreliable) also tries REMOVED things (blue). Inputs are never modified.
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
from lidar_update.gravity_search import floor_height  # noqa: E402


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


def write_ply(path, xyz, rgb):
    n = len(xyz)
    hdr = ("ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float x\nproperty float y\n"
           "property float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n" % n)
    rec = np.empty(n, dtype=[("p", "<f4", 3), ("c", "u1", 3)])
    rec["p"], rec["c"] = xyz, rgb
    with open(path, "wb") as f:
        f.write(hdr.encode())
        f.write(rec.tobytes())


def cluster(P, dist, floor, min_points, vox=0.1):
    """Group points into compact clusters (connected 10 cm voxels). Returns (rows, mask of kept points)."""
    rows, keep = [], np.zeros(len(P), bool)
    if len(P) == 0:
        return rows, keep
    k = np.floor(P / vox).astype(int)
    k -= k.min(0)
    grid = np.zeros(k.max(0) + 1, bool)
    grid[k[:, 0], k[:, 1], k[:, 2]] = True
    lab, nlab = ndimage.label(grid, structure=np.ones((3, 3, 3)))
    ids = lab[k[:, 0], k[:, 1], k[:, 2]]
    for c in range(1, nlab + 1):
        m = ids == c
        if m.sum() < min_points:
            continue
        Q = P[m]
        size = np.ptp(Q, axis=0)
        if size.max() > 2.0 or size.max() < 0.2:
            continue
        rows.append(dict(n=int(m.sum()), x=Q[:, 0].mean(), y=Q[:, 1].mean(), z=Q[:, 2].mean(),
                         size_x=size[0], size_y=size[1], height_above_floor=Q[:, 2].max() - floor,
                         bottom_above_floor=Q[:, 2].min() - floor, mean_dist=float(dist[m].mean())))
        keep |= m
    order = sorted(range(len(rows)), key=lambda i: -rows[i]["n"])
    return [rows[i] for i in order], keep


def write_csv(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["id"] + (list(rows[0].keys()) if rows else []))
        for i, r in enumerate(rows):
            w.writerow([i] + [round(v, 3) if isinstance(v, float) else v for v in r.values()])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--lidar", required=True)
    ap.add_argument("--recon", required=True)
    ap.add_argument("--transform", required=True, help="gravity_align.json (uses 'chosen') or a 4x4 .npy/.json")
    ap.add_argument("--threshold", type=float, default=0.25)
    ap.add_argument("--edge-margin", type=float, default=0.6, help="ignore points this close to the room outline")
    ap.add_argument("--min-points", type=int, default=300)
    ap.add_argument("--removed", action="store_true",
                    help="EXPERIMENTAL, off by default: also look for objects in the LiDAR that are gone. On the test "
                         "scene every flagged spot was a place the photos missed, not a real removal.")
    ap.add_argument("--min-floor-density", type=float, default=500.0,
                    help="a LiDAR cluster counts as REMOVED only if the new scan shows the floor there "
                         "(reconstruction floor points per m2). 0 = off. Without it, places the photos never covered "
                         "look like removals.")
    ap.add_argument("--out", default="results/change")
    a = ap.parse_args()

    tj = json.load(open(a.transform))
    T = np.array(tj["chosen"]["transform"] if isinstance(tj, dict) and "chosen" in tj else tj)
    L = load_xyz(a.lidar)
    R = load_xyz(a.recon)
    R = (T[:3, :3] @ R.T).T + T[:3, 3]
    floor = floor_height(L)
    ceil = float(np.percentile(L[:, 2], 99))
    d = cKDTree(L).query(R)[0]

    cell = 0.25
    lo = L[:, :2].min(0) - 1
    ij = np.floor((L[:, :2] - lo) / cell).astype(int)
    occ = np.zeros(ij.max(0) + 2, bool)
    occ[ij[:, 0], ij[:, 1]] = True
    room = ndimage.binary_fill_holes(ndimage.binary_closing(occ, iterations=3))
    inner = ndimage.binary_erosion(room, iterations=int(round(a.edge_margin / cell)))
    rij = np.floor((R[:, :2] - lo) / cell).astype(int)
    ok = (rij >= 0).all(1) & (rij < inner.shape).all(1)
    inside = np.zeros(len(R), bool)
    inside[ok] = inner[rij[ok, 0], rij[ok, 1]]
    cand = (d > a.threshold) & inside & (R[:, 2] > floor + 0.10) & (R[:, 2] < ceil - 0.15)
    print(f"floor z {floor:.2f}, ceiling z {ceil:.2f}; {cand.sum()} candidate points of {len(R)}")

    P = R[cand]
    cidx = np.flatnonzero(cand)
    rows, kmask = cluster(P, d[cand], floor, a.min_points)
    flagged = np.zeros(len(R), bool)
    flagged[cidx[kmask]] = True
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    write_csv(out / "clusters.csv", rows)
    print(f"ADDED: {len(rows)} compact clusters (>= {a.min_points} points, 0.2-2 m across):")
    for i, r in enumerate(rows[:10]):
        print(f"  #{i}: {r['n']} pts at ({r['x']:.2f}, {r['y']:.2f}), {r['size_x']:.2f} x {r['size_y']:.2f} m, "
              f"top {r['height_above_floor']:.2f} m above floor, bottom {r['bottom_above_floor']:.2f} m, "
              f"mean gap {r['mean_dist'] * 100:.0f} cm")

    rowsL, removed = [], np.zeros(len(L), bool)
    if a.removed:   # experimental: gave only false alarms on the test scene (docs/FINDINGS.md)
        # ---- REMOVED: LiDAR points with no reconstruction nearby, only where the reconstruction actually looked
        cov = np.zeros_like(room)
        Rb = R[(R[:, 2] > floor + 0.1) & (R[:, 2] < floor + 1.8)]
        rb = np.floor((Rb[:, :2] - lo) / cell).astype(int)
        okb = (rb >= 0).all(1) & (rb < cov.shape).all(1)
        cnt = np.zeros(cov.shape)
        np.add.at(cnt, (rb[okb, 0], rb[okb, 1]), 1)
        cov = ndimage.binary_dilation(cnt >= 20, iterations=2)
        covered = cov & inner
        dl = cKDTree(R[::2]).query(L)[0]
        lij = np.floor((L[:, :2] - lo) / cell).astype(int)
        lok = (lij >= 0).all(1) & (lij < covered.shape).all(1)
        lin = np.zeros(len(L), bool)
        lin[lok] = covered[lij[lok, 0], lij[lok, 1]]
        candL = (dl > a.threshold) & lin & (L[:, 2] > floor + 0.10) & (L[:, 2] < floor + 1.8)
        PL = L[candL]
        rowsL, kL = cluster(PL, dl[candL], floor, max(100, a.min_points // 3))
        ftree = cKDTree(R[(R[:, 2] > floor - 0.1) & (R[:, 2] < floor + 0.15)][:, :2])
        for r in rowsL:
            rad = 0.5 * max(r["size_x"], r["size_y"])
            r["floor_pts_per_m2"] = len(ftree.query_ball_point([r["x"], r["y"]], rad)) / (np.pi * rad ** 2)
        write_csv(out / "clusters_removed_all.csv", rowsL)
        n_all = len(rowsL)
        rowsL = [r for r in rowsL if r["floor_pts_per_m2"] >= a.min_floor_density]
        write_csv(out / "clusters_removed.csv", rowsL)
        keepL = np.zeros(len(PL), bool)
        if rowsL:
            cents = np.array([[r["x"], r["y"], r["z"]] for r in rowsL])
            lab_ok = cKDTree(cents).query(PL[kL])[0] < 1.2
            keepL[np.flatnonzero(kL)[lab_ok]] = True
        removed = np.zeros(len(L), bool)
        removed[np.flatnonzero(candL)[keepL]] = True
        print(f"REMOVED (in LiDAR, missing from the new reconstruction, floor visible there): {len(rowsL)} of {n_all} compact clusters:")
        for i, r in enumerate(rowsL[:10]):
            print(f"  #{i}: {r['n']} pts at ({r['x']:.2f}, {r['y']:.2f}), {r['size_x']:.2f} x {r['size_y']:.2f} m, "
                  f"top {r['height_above_floor']:.2f} m above floor, bottom {r['bottom_above_floor']:.2f} m, "
                  f"mean gap {r['mean_dist'] * 100:.0f} cm, floor {r['floor_pts_per_m2']:.0f} pts/m2")

    rng = np.random.default_rng(0)
    keep = np.flatnonzero(~flagged & (d < 1.0))
    keep = rng.choice(keep, min(300000, len(keep)), replace=False)
    pts = np.vstack([R[keep], R[flagged], L[removed]])
    col = np.vstack([np.full((len(keep), 3), 170, np.uint8), np.tile(np.array([220, 30, 30], np.uint8), (flagged.sum(), 1)),
                     np.tile(np.array([30, 90, 220], np.uint8), (removed.sum(), 1))])
    write_ply(out / "changes_colored.ply", pts.astype(np.float32), col)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(7, 7), dpi=130)
    sub = L[rng.choice(len(L), min(200000, len(L)), replace=False)]
    ax.scatter(sub[:, 0], sub[:, 1], s=0.2, c="#c9ccd1", linewidths=0, rasterized=True)
    ax.scatter(R[flagged][:, 0], R[flagged][:, 1], s=1.5, c="#c4321f", linewidths=0, rasterized=True)
    ax.scatter(L[removed][:, 0], L[removed][:, 1], s=1.5, c="#1f5fa8", linewidths=0, rasterized=True)
    for i, r in enumerate(rows[:8]):
        ax.annotate(f"+{i}  {max(r['size_x'], r['size_y']) * 100:.0f} cm", (r["x"], r["y"]), xytext=(10, 10),
                    textcoords="offset points", fontsize=9, color="#222",
                    arrowprops=dict(arrowstyle="-", color="#555", lw=0.6))
    for i, r in enumerate(rowsL[:8]):
        ax.annotate(f"-{i}  {max(r['size_x'], r['size_y']) * 100:.0f} cm", (r["x"], r["y"]), xytext=(-48, -14),
                    textcoords="offset points", fontsize=9, color="#1f5fa8",
                    arrowprops=dict(arrowstyle="-", color="#1f5fa8", lw=0.6))
    ax.set_aspect("equal")
    ax.set_xlabel("x (m, LiDAR frame)")
    ax.set_ylabel("y (m, LiDAR frame)")
    ax.set_title("Red: new in the reconstruction.  Grey: LiDAR footprint" + ("  Blue: gone (experimental)" if a.removed else ""), fontsize=10)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    fig.tight_layout()
    fig.savefig(out / "changes_map.png")
    print(f"wrote {out}/clusters.csv, changes_colored.ply, changes_map.png")


if __name__ == "__main__":
    main()
