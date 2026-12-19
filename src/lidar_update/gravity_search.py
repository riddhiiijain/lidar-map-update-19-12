"""Gravity-constrained global search: find scale, yaw and shift of a reconstruction inside a LiDAR room.

Why: generic feature matching (FPFH + RANSAC) failed on this plain, mostly flat room. Here we use what we
know: in the LiDAR the floor is horizontal and z is up. In the reconstruction "up" is unknown (arbitrary
frame), but it is one of the normals of the big planes, so we try each candidate and each sign.
For each up-hypothesis the remaining unknowns are scale, yaw and an xy shift (z shift is fixed by the
floor). Those are searched on a 2-D top-down image of mid-height points (walls and furniture), with
one FFT cross-correlation per (scale, yaw) giving ALL shifts at once. The best few are refined with ICP.

Numpy + scipy only. Never uses hand-picked points.
"""
import numpy as np

from . import similarity as sim


def rotation_taking_to_z(u):
    """Rotation matrix R with R @ u = (0, 0, 1)."""
    u = np.asarray(u, float) / np.linalg.norm(u)
    z = np.array([0.0, 0.0, 1.0])
    v = np.cross(u, z)
    c = float(u @ z)
    s = np.linalg.norm(v)
    if s < 1e-12:
        return np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + k + k @ k * ((1 - c) / s ** 2)


def up_candidates(planes_normals, tol_deg=10.0):
    """Cluster plane normals (sign-free) and return each cluster direction with both signs."""
    clusters = []
    for n in planes_normals:
        n = np.asarray(n, float) / np.linalg.norm(np.asarray(n, float))
        for c in clusters:
            if abs(n @ c[0]) > np.cos(np.radians(tol_deg)):
                break
        else:
            clusters.append([n])
    out = []
    for c in clusters:
        d = c[0]
        out.extend([d, -d])
    return out


def _band(points, lo=0.25, hi=0.75):
    z0, z1 = np.percentile(points[:, 2], [2, 98])
    keep = (points[:, 2] > z0 + lo * (z1 - z0)) & (points[:, 2] < z0 + hi * (z1 - z0))
    return points[keep]


def _raster(xy, origin, cell, n):
    ij = np.floor((xy - origin) / cell).astype(int)
    ok = (ij >= 0).all(1) & (ij < n).all(1)
    img = np.zeros((n, n))
    np.add.at(img, (ij[ok, 0], ij[ok, 1]), 1.0)
    return img


def _blur(img, sigma_cells=1.5):
    from scipy.ndimage import gaussian_filter
    return gaussian_filter((img > 0).astype(float), sigma_cells)


def floor_height(points, bins=0.05, lowest_fraction=0.5):
    """z of the strongest horizontal surface in the lower part of the height range."""
    z0, z1 = np.percentile(points[:, 2], [1, 99])
    h, e = np.histogram(points[:, 2], bins=np.arange(z0, z1 + bins, bins))
    lim = max(1, int(len(h) * lowest_fraction))
    i = int(np.argmax(h[:lim]))
    return float(e[i] + bins / 2)


def search(lidar, recon, up_dirs, scales, yaw_step_deg=5.0, cell=0.1, top_k=10, n=512, seed=0, verbose=False):
    """Return a ranked list of hypotheses: dict(score, scale, yaw, up, T) with T recon -> LiDAR.

    lidar: (N,3) in the LiDAR frame (z up). recon: (M,3) in its own frame. Both should be cropped of
    far outliers and thinned to a few hundred thousand points.
    """
    rng = np.random.default_rng(seed)
    Lb = _band(lidar)
    lo = Lb[:, :2].min(0) - 1.0
    Limg = _blur(_raster(Lb[:, :2], lo, cell, n))
    FL = np.fft.fft2(Limg)
    z_floor_L = floor_height(lidar)
    hyps = []
    total = len(up_dirs) * len(scales)
    done = 0
    for u in up_dirs:
        Ru = rotation_taking_to_z(u)
        P = recon @ Ru.T
        z_floor_R = floor_height(P)
        Pb = _band(P)
        c0 = Pb[:, :2].mean(0)
        base = Pb[:, :2] - c0
        for s in scales:
            if verbose:
                done += 1
                print(f"  search {done}/{total} (scale {s:.3f})", flush=True)
            for yaw in np.arange(0, 360, yaw_step_deg):
                a = np.radians(yaw)
                Rz = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
                xy = (base @ Rz.T) * s
                Rimg = _blur(_raster(xy, np.array([-n * cell / 2, -n * cell / 2]), cell, n))
                nr = np.linalg.norm(Rimg)
                if nr == 0:
                    continue
                corr = np.fft.ifft2(FL * np.conj(np.fft.fft2(Rimg))).real / nr
                k = np.unravel_index(int(np.argmax(corr)), corr.shape)
                kk = np.array([k[0] if k[0] < n // 2 else k[0] - n, k[1] if k[1] < n // 2 else k[1] - n])
                t_xy = lo + kk * cell                                  # image-origin offset, see below
                # recon point p (centred, scaled) sits at pixel (p + n*cell/2)/cell ; shifted by kk pixels
                # it lands at LiDAR pixel index -> world lo + (that index)*cell
                shift = lo + (n * cell / 2) + kk * cell
                hyps.append((float(corr[k]), s, yaw, u, Ru, c0, shift, z_floor_R, z_floor_L))
    hyps.sort(key=lambda h: -h[0])
    out = []
    for score, s, yaw, u, Ru, c0, shift, zr, zl in hyps[:top_k]:
        a = np.radians(yaw)
        Rz3 = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1.0]])
        # p_L = s * Rz3 @ Ru @ (p - [c0, 0]-ish) + shift  ; build as a 4x4 similarity
        A = s * Rz3 @ Ru
        # centre removal acts after Ru in rotated coordinates: q = Ru p ; q_xy -= c0
        t = np.zeros(3)
        q_off = np.array([c0[0], c0[1], 0.0])
        t = np.array([shift[0], shift[1], zl]) - s * Rz3 @ (q_off + np.array([0, 0, zr]))
        T = np.eye(4)
        T[:3, :3] = A
        T[:3, 3] = t
        out.append({"score": score, "scale": float(s), "yaw": float(yaw), "up": np.asarray(u).tolist(), "T": T})
    return out


def refine_and_rank(lidar, recon, hypotheses, n_target=120000, n_source=40000, inlier_dist=0.05, seed=0):
    """ICP (rigid, scale fixed) on each hypothesis; rank by the fraction of recon points within inlier_dist."""
    from scipy.spatial import cKDTree

    from . import icp as icp_mod

    rng = np.random.default_rng(seed)
    tgt = lidar[rng.choice(len(lidar), min(n_target, len(lidar)), replace=False)]
    nrm = icp_mod.estimate_normals(tgt, k=15)
    tree = cKDTree(tgt)
    src = recon[rng.choice(len(recon), min(n_source, len(recon)), replace=False)]
    ranked = []
    for h in hypotheses:
        T0 = h["T"]
        moved = (T0[:3, :3] @ src.T).T + T0[:3, 3]
        res = icp_mod.icp_point_to_plane(moved, tgt, nrm, max_dist=0.5, max_iter=60)
        Ti = res["transform"]
        T = Ti @ T0
        final = (T[:3, :3] @ src.T).T + T[:3, 3]
        d = tree.query(final)[0]
        ranked.append({**h, "T": T, "inlier_frac": float((d < inlier_dist).mean()), "median_cm": float(np.median(d) * 100)})
    ranked.sort(key=lambda r: -r["inlier_frac"])
    return ranked


def distinct(hypotheses, n=6):
    """Keep the best few hypotheses that differ in up-direction, scale or yaw."""
    out, seen = [], []
    for h in hypotheses:
        u = np.asarray(h["up"])
        key = (round(h["scale"], 2), int(h["yaw"] // 15))
        if any(abs(u @ v) > 0.99 and (u @ v) > 0 and key == k for v, k in seen):
            continue
        seen.append((u, key))
        out.append(h)
        if len(out) == n:
            break
    return out


def refine_scale(lidar, recon, hyp, rel=np.arange(-0.06, 0.0601, 0.01), n_target=120000, n_source=15000,
                 inlier_dist=0.05, seed=0, _cache={}):
    """For one hypothesis: try scale x (1+r) about the cloud's centre, run ICP at each, keep the best overlap."""
    from scipy.spatial import cKDTree

    from . import icp as icp_mod

    rng = np.random.default_rng(seed)
    key = (id(lidar), n_target)
    if key not in _cache:
        tgt = lidar[rng.choice(len(lidar), min(n_target, len(lidar)), replace=False)]
        _cache[key] = (tgt, icp_mod.estimate_normals(tgt, k=15), cKDTree(tgt))
    tgt, nrm, tree = _cache[key]
    src = recon[rng.choice(len(recon), min(n_source, len(recon)), replace=False)]
    mu = src.mean(0)
    T0 = hyp["T"]
    c = T0[:3, :3] @ mu + T0[:3, 3]
    best = None
    for r in rel:
        T1 = T0.copy()
        T1[:3, :3] = T0[:3, :3] * (1 + r)
        T1[:3, 3] = c - T1[:3, :3] @ mu
        moved = (T1[:3, :3] @ src.T).T + T1[:3, 3]
        res = icp_mod.icp_point_to_plane(moved, tgt, nrm, max_dist=0.3, max_iter=40)
        T = res["transform"] @ T1
        final = (T[:3, :3] @ src.T).T + T[:3, 3]
        d = tree.query(final)[0]
        cand = {**hyp, "T": T, "inlier_frac": float((d < inlier_dist).mean()), "median_cm": float(np.median(d) * 100),
                "scale": float(np.cbrt(np.linalg.det(T[:3, :3])))}
        if best is None or cand["inlier_frac"] > best["inlier_frac"]:
            best = cand
    return best
