"""Compare this repo's ICP with Open3D's on synthetic clouds with a known answer.

Needs: pip install numpy scipy open3d
Run:   python scripts/compare_icp_open3d.py

For several known misalignments it reports rotation error (deg) and translation error
for (a) our point-to-point ICP, (b) Open3D point-to-point, (c) our point-to-plane ICP,
(d) Open3D point-to-plane. Differences point at details worth understanding: correspondence
distance cut-offs, convergence criteria, normal estimation.
"""
import sys
from pathlib import Path

import numpy as np
import open3d as o3d

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tests"))
from lidar_update import icp, metrics, similarity as sim  # noqa: E402
from test_icp import room_cloud, make_true  # noqa: E402

reg = o3d.pipelines.registration


def to_o3d(points, normals=None):
    pc = o3d.geometry.PointCloud()
    pc.points = o3d.utility.Vector3dVector(points)
    if normals is not None:
        pc.normals = o3d.utility.Vector3dVector(normals)
    return pc


def run_case(deg, shift, max_dist=0.5):
    target = room_cloud(seed=0)
    true = make_true(deg=deg, shift=shift)
    source = sim.apply(np.linalg.inv(true), target[::3])
    normals = icp.estimate_normals(target)
    rows = {}

    r = icp.icp_point_to_point(source, target, max_dist=max_dist, max_iter=100)
    rows["ours point-to-point"] = metrics.transform_errors(r["transform"], true)

    o = reg.registration_icp(to_o3d(source), to_o3d(target), max_dist, np.eye(4),
                             reg.TransformationEstimationPointToPoint(),
                             reg.ICPConvergenceCriteria(max_iteration=100))
    rows["open3d point-to-point"] = metrics.transform_errors(o.transformation, true)

    r = icp.icp_point_to_plane(source, target, normals, max_dist=max_dist, max_iter=60)
    rows["ours point-to-plane"] = metrics.transform_errors(r["transform"], true)

    o = reg.registration_icp(to_o3d(source), to_o3d(target, normals), max_dist, np.eye(4),
                             reg.TransformationEstimationPointToPlane(),
                             reg.ICPConvergenceCriteria(max_iteration=60))
    rows["open3d point-to-plane"] = metrics.transform_errors(o.transformation, true)
    return rows


def main():
    print(f"Open3D {o3d.__version__}")
    for deg, shift in [(2.0, (0.05, 0.0, 0.0)), (5.0, (0.10, -0.05, 0.03)), (10.0, (0.2, 0.1, 0.0))]:
        print(f"\nTrue misalignment: {deg} deg about Z, shift {shift}")
        print(f"{'method':24s} {'rot err (deg)':>14s} {'trans err':>10s} {'success':>8s}")
        for name, e in run_case(deg, shift).items():
            print(f"{name:24s} {e['rotation_deg']:14.4f} {e['translation']:10.5f} {str(metrics.is_success(e)):>8s}")


if __name__ == "__main__":
    main()
