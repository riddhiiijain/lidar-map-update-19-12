"""Harder ICP comparison: our ICP versus Open3D's on messy synthetic data with a KNOWN answer.

What is harder than scripts/compare_icp_open3d.py:
  - the source is an independent sampling of the room, so no source point has an exact twin in the target;
  - noise is added to the source;
  - a patch of the source is missing (partial overlap);
  - a "chair" and a few stray points are added to the source (things that changed or are not in the map);
  - larger starting misalignments.

Run:  python scripts/compare_icp_hard.py        (needs numpy, scipy, open3d)
Without open3d only our two methods are shown.
"""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tests"))
from lidar_update import icp, metrics, similarity as sim  # noqa: E402
from test_icp import room_cloud, make_true  # noqa: E402

try:
    import open3d as o3d
    reg = o3d.pipelines.registration
except ImportError:
    o3d = None

MAX_DIST = 0.30


def box_surface(rng, centre, size, n):
    """Random points on the surface of a box (a stand-in for a chair)."""
    pts = rng.uniform(-0.5, 0.5, (n, 3))
    face = rng.integers(0, 3, n)
    side = rng.choice([-0.5, 0.5], n)
    pts[np.arange(n), face] = side
    return pts * np.asarray(size) + np.asarray(centre)


def make_source(case, rng):
    """Source cloud in the TARGET frame, before the starting misalignment is applied."""
    src = room_cloud(seed=11, n=700)                       # independent sampling of the same room
    if case in ("noise", "missing", "chair"):
        src = src + rng.normal(scale=0.005, size=src.shape)   # 5 mm extra noise
    if case in ("missing", "chair"):
        keep = ~((src[:, 0] > 2.0) & (src[:, 1] < 1.5))      # remove a patch of the room
        src = src[keep]
    if case == "chair":
        src = np.vstack([src,
                         box_surface(rng, (2.8, 1.8, 0.45), (0.5, 0.5, 0.9), 400),     # the "chair"
                         rng.uniform([-1, -1, -0.5], [5, 4, 3.5], (40, 3))])             # stray points
    return src


def to_o3d(points, normals=None):
    pc = o3d.geometry.PointCloud()
    pc.points = o3d.utility.Vector3dVector(points)
    if normals is not None:
        pc.normals = o3d.utility.Vector3dVector(normals)
    return pc


def run(case, deg, shift, seed=0):
    rng = np.random.default_rng(seed)
    target = room_cloud(seed=0, n=1500)
    true = make_true(deg=deg, shift=shift)
    source = sim.apply(np.linalg.inv(true), make_source(case, rng))
    normals = icp.estimate_normals(target)
    rows = {}
    r = icp.icp_point_to_point(source, target, max_dist=MAX_DIST, max_iter=100)
    rows["ours point-to-point"] = metrics.transform_errors(r["transform"], true)
    r = icp.icp_point_to_plane(source, target, normals, max_dist=MAX_DIST, max_iter=60)
    rows["ours point-to-plane"] = metrics.transform_errors(r["transform"], true)
    if o3d is not None:
        o = reg.registration_icp(to_o3d(source), to_o3d(target), MAX_DIST, np.eye(4),
                                 reg.TransformationEstimationPointToPoint(),
                                 reg.ICPConvergenceCriteria(max_iteration=100))
        rows["open3d point-to-point"] = metrics.transform_errors(o.transformation, true)
        o = reg.registration_icp(to_o3d(source), to_o3d(target, normals), MAX_DIST, np.eye(4),
                                 reg.TransformationEstimationPointToPlane(),
                                 reg.ICPConvergenceCriteria(max_iteration=60))
        rows["open3d point-to-plane"] = metrics.transform_errors(o.transformation, true)
    return rows


def main():
    print("Open3D", o3d.__version__ if o3d else "not installed (showing our methods only)")
    cases = [("clean", "independent sampling only"),
             ("noise", "+ 5 mm noise"),
             ("missing", "+ noise + missing patch"),
             ("chair", "+ noise + missing patch + chair + stray points")]
    starts = [(5.0, (0.10, -0.05, 0.03)), (15.0, (0.30, 0.15, 0.05)), (30.0, (0.6, 0.3, 0.1))]
    for case, desc in cases:
        for deg, shift in starts:
            print(f"\n[{case}] {desc}; start {deg} deg about Z, shift {shift}")
            print(f"  {'method':24s} {'rot err (deg)':>14s} {'trans err (m)':>14s} {'success':>8s}")
            for name, e in run(case, deg, shift).items():
                print(f"  {name:24s} {e['rotation_deg']:14.3f} {e['translation']:14.4f} {str(metrics.is_success(e)):>8s}")
    print("\nSuccess = rotation error < 2 deg and translation error < 5 cm.")


if __name__ == "__main__":
    main()
