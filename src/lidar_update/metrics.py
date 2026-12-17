"""Evaluation metrics, fixed BEFORE building the pipeline (Step 2).

Definitions (see docs/METRICS.md):
  rotation error (deg)    angle of R_est^T R_true
  translation error       |t_est - t_true|, in map units, after normalising scale
  scale error (%)         100 * (s_est - s_true) / s_true
  cloud-to-cloud          nearest-neighbour distance source -> target: mean, median, 95th percentile
  inlier ratio            fraction of source points closer than a threshold
  check-point error       distance at landmarks that were NEVER used to compute the transform
  success                 rotation error < 2 deg AND translation error < 0.05 (5 cm if units are metres)
"""
import numpy as np
from scipy.spatial import cKDTree

from . import similarity as sim

SUCCESS_ROT_DEG = 2.0
SUCCESS_TRANS = 0.05


def decompose(mat):
    mat = np.asarray(mat, dtype=float)
    s = sim.scale_of(mat)
    return s, mat[:3, :3] / s, mat[:3, 3]


def rotation_error_deg(r_est, r_true):
    cos = (np.trace(r_est.T @ r_true) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(cos, -1.0, 1.0))))


def transform_errors(est, true):
    s_e, r_e, t_e = decompose(est)
    s_t, r_t, t_t = decompose(true)
    return {
        "rotation_deg": rotation_error_deg(r_e, r_t),
        "translation": float(np.linalg.norm(t_e - t_t)),
        "scale_percent": float(100.0 * (s_e - s_t) / s_t),
    }


def is_success(errs, rot_deg=SUCCESS_ROT_DEG, trans=SUCCESS_TRANS):
    return bool(errs["rotation_deg"] < rot_deg and errs["translation"] < trans)


def cloud_to_cloud(source, target, inlier_threshold=0.05):
    d = cKDTree(target).query(source)[0]
    return {"mean": float(d.mean()), "median": float(np.median(d)),
            "p95": float(np.percentile(d, 95)), "inlier_ratio": float((d < inlier_threshold).mean())}


def check_point_errors(mat, src_checks, dst_checks):
    """Distances at held-out landmark pairs. These are the honest accuracy numbers."""
    e = np.linalg.norm(sim.apply(mat, src_checks) - np.asarray(dst_checks, dtype=float), axis=1)
    return {"errors": e.tolist(), "mean": float(e.mean()), "max": float(e.max()),
            "rmse": float(np.sqrt(np.mean(e ** 2)))}
