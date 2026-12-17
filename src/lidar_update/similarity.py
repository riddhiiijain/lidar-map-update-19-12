"""Similarity transform (scale, rotation, translation) between matched 3D points.

This is the Umeyama (1991) least-squares method. With with_scale=False it is the
Kabsch algorithm. Maps `src` points onto `dst` points:  dst ~ scale * R @ src + t.
"""
import numpy as np


def umeyama(src, dst, with_scale=True):
    """Return (scale, R, t) minimising sum |dst_i - (scale * R @ src_i + t)|^2."""
    src = np.asarray(src, dtype=float)
    dst = np.asarray(dst, dtype=float)
    if src.shape != dst.shape or src.ndim != 2 or src.shape[1] != 3:
        raise ValueError("src and dst must both have shape (N, 3)")
    if len(src) < 3:
        raise ValueError("Need at least 3 point pairs")
    if not (np.isfinite(src).all() and np.isfinite(dst).all()):
        raise ValueError("Non-finite coordinates")
    mu_s, mu_d = src.mean(0), dst.mean(0)
    xs, xd = src - mu_s, dst - mu_d
    if min(np.linalg.matrix_rank(xs), np.linalg.matrix_rank(xd)) < 2:
        raise ValueError("Points must not all lie on one straight line")
    u, sing, vt = np.linalg.svd(xd.T @ xs / len(src))
    d = np.eye(3)
    d[2, 2] = np.sign(np.linalg.det(u) * np.linalg.det(vt))  # no reflections
    rot = u @ d @ vt
    if with_scale:
        scale = np.trace(np.diag(sing) @ d) / np.mean(np.sum(xs * xs, axis=1))
    else:
        scale = 1.0
    trans = mu_d - scale * rot @ mu_s
    return float(scale), rot, trans


def to_matrix(scale, rot, trans):
    """4x4 homogeneous matrix with the scale folded into the rotation block."""
    mat = np.eye(4)
    mat[:3, :3] = scale * rot
    mat[:3, 3] = trans
    return mat


def apply(mat, points):
    points = np.asarray(points, dtype=float)
    return points @ mat[:3, :3].T + mat[:3, 3]


def scale_of(mat):
    return float(np.cbrt(np.linalg.det(mat[:3, :3])))


def fit_errors(src, dst, with_scale=True):
    """Per-point distances at the points used for fitting (a FITTING error)."""
    s, r, t = umeyama(src, dst, with_scale)
    return np.linalg.norm(apply(to_matrix(s, r, t), src) - dst, axis=1)


def rmse(errors):
    errors = np.asarray(errors, dtype=float)
    return float(np.sqrt(np.mean(errors ** 2)))


def leave_one_out_errors(src, dst, with_scale=True):
    """Fit without point i, then measure the distance at point i.

    A first honest (independent) error estimate when you only have a few pairs.
    """
    src = np.asarray(src, dtype=float)
    dst = np.asarray(dst, dtype=float)
    out, scales = [], []
    for i in range(len(src)):
        keep = np.arange(len(src)) != i
        s, r, t = umeyama(src[keep], dst[keep], with_scale)
        pred = s * r @ src[i] + t
        out.append(float(np.linalg.norm(pred - dst[i])))
        scales.append(s)
    return np.array(out), np.array(scales)
