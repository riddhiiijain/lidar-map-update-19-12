"""Minimal ICP (Besl and McKay 1992; Chen and Medioni 1992), written for understanding.

Point-to-point ICP: repeat { match each source point to its nearest target point;
solve the best rigid transform for those pairs (Kabsch); apply it }.
Point-to-plane ICP: same matching, but minimise the distance along the target
normal, which converges faster on flat surfaces such as walls and floors.

Both need a reasonable starting alignment: nearest-neighbour matching is only
correct when the clouds are already close. With a bad start the matches are wrong
and ICP converges to a wrong local minimum (see tests/test_icp.py).
"""
import numpy as np
from scipy.spatial import cKDTree

from . import similarity as sim


def estimate_normals(points, k=20):
    """Per-point unit normals from PCA of the k nearest neighbours."""
    points = np.asarray(points, dtype=float)
    _, idx = cKDTree(points).query(points, k=min(k, len(points)))
    normals = np.empty_like(points)
    for i, nb in enumerate(idx):
        q = points[nb] - points[nb].mean(0)
        normals[i] = np.linalg.svd(q, full_matrices=False)[2][-1]
    return normals


def _result(mat, rmse_history, iterations, converged, inlier_ratio):
    return {"transform": mat, "rmse_history": rmse_history, "iterations": iterations,
            "converged": converged, "inlier_ratio": inlier_ratio}


def icp_point_to_point(source, target, init=None, max_dist=np.inf, max_iter=50, tol=1e-8):
    """Rigid point-to-point ICP. Returns a dict with the 4x4 transform source -> target."""
    source = np.asarray(source, dtype=float)
    target = np.asarray(target, dtype=float)
    mat = np.eye(4) if init is None else np.asarray(init, dtype=float).copy()
    tree = cKDTree(target)
    moved = sim.apply(mat, source)
    history, prev, converged, ratio = [], np.inf, False, 0.0
    for it in range(1, max_iter + 1):
        dist, nn = tree.query(moved)
        keep = dist < max_dist
        ratio = float(keep.mean())
        if keep.sum() < 3:
            break
        _, r, t = sim.umeyama(moved[keep], target[nn[keep]], with_scale=False)
        step = sim.to_matrix(1.0, r, t)
        mat = step @ mat
        moved = sim.apply(mat, source)
        rmse = float(np.sqrt(np.mean(dist[keep] ** 2)))
        history.append(rmse)
        if abs(prev - rmse) < tol:
            converged = True
            break
        prev = rmse
    return _result(mat, history, len(history), converged, ratio)


def icp_point_to_plane(source, target, target_normals=None, init=None,
                       max_dist=np.inf, max_iter=50, tol=1e-8):
    """Rigid point-to-plane ICP using the small-angle linearisation."""
    source = np.asarray(source, dtype=float)
    target = np.asarray(target, dtype=float)
    normals = estimate_normals(target) if target_normals is None else np.asarray(target_normals, dtype=float)
    mat = np.eye(4) if init is None else np.asarray(init, dtype=float).copy()
    tree = cKDTree(target)
    moved = sim.apply(mat, source)
    history, prev, converged, ratio = [], np.inf, False, 0.0
    for it in range(1, max_iter + 1):
        dist, nn = tree.query(moved)
        keep = dist < max_dist
        ratio = float(keep.mean())
        if keep.sum() < 6:
            break
        p, q, n = moved[keep], target[nn[keep]], normals[nn[keep]]
        a = np.hstack([np.cross(p, n), n])          # unknowns: rotation vector, translation
        b = np.einsum("ij,ij->i", n, q - p)         # signed distance along the normal
        x = np.linalg.lstsq(a, b, rcond=None)[0]
        rx, ry, rz = x[:3]
        rot = np.array([[1, -rz, ry], [rz, 1, -rx], [-ry, rx, 1]])
        u, _, vt = np.linalg.svd(rot)               # project back to a proper rotation
        rot = u @ vt
        step = sim.to_matrix(1.0, rot, x[3:])
        mat = step @ mat
        moved = sim.apply(mat, source)
        rmse = float(np.sqrt(np.mean(np.einsum("ij,ij->i", n, q - moved[keep]) ** 2)))
        history.append(rmse)
        if abs(prev - rmse) < tol:
            converged = True
            break
        prev = rmse
    return _result(mat, history, len(history), converged, ratio)
