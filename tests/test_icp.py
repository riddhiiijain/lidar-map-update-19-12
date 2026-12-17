import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from lidar_update import icp, metrics, similarity as sim  # noqa: E402


def room_cloud(seed=0, n=1500):
    """A corner of a room: floor and two walls, so every axis is constrained."""
    rng = np.random.default_rng(seed)
    floor = np.c_[rng.uniform(0, 4, n), rng.uniform(0, 3, n), np.zeros(n)]
    wall1 = np.c_[np.zeros(n), rng.uniform(0, 3, n), rng.uniform(0, 2.5, n)]
    wall2 = np.c_[rng.uniform(0, 4, n), np.zeros(n), rng.uniform(0, 2.5, n)]
    return np.vstack([floor, wall1, wall2]) + rng.normal(scale=0.002, size=(3 * n, 3))


def rot_z(deg):
    a = np.radians(deg)
    return np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])


def make_true(deg=5.0, shift=(0.10, -0.05, 0.03)):
    return sim.to_matrix(1.0, rot_z(deg), np.array(shift))


def test_point_to_point_recovers_small_misalignment():
    target = room_cloud()
    true = make_true()
    source = sim.apply(np.linalg.inv(true), target[::3])
    res = icp.icp_point_to_point(source, target, max_iter=100)
    errs = metrics.transform_errors(res["transform"], true)
    assert errs["rotation_deg"] < 0.5
    assert errs["translation"] < 0.02
    assert res["rmse_history"][-1] < res["rmse_history"][0]


def test_point_to_plane_recovers_small_misalignment():
    target = room_cloud(seed=1)
    true = make_true(deg=4.0)
    source = sim.apply(np.linalg.inv(true), target[::3])
    res = icp.icp_point_to_plane(source, target, max_iter=60)
    errs = metrics.transform_errors(res["transform"], true)
    assert errs["rotation_deg"] < 0.5
    assert errs["translation"] < 0.02


def test_icp_fails_without_a_good_initial_alignment():
    """Self-test question 1: bad start -> wrong matches -> wrong answer."""
    target = room_cloud(seed=2)
    true = make_true(deg=150.0, shift=(1.5, 1.0, 0.2))
    source = sim.apply(np.linalg.inv(true), target[::3])
    res = icp.icp_point_to_point(source, target, max_iter=100)
    errs = metrics.transform_errors(res["transform"], true)
    assert not metrics.is_success(errs)


def test_metrics_zero_for_identical_transforms():
    t = make_true()
    e = metrics.transform_errors(t, t)
    assert e["rotation_deg"] == 0.0 or e["rotation_deg"] < 1e-6
    assert e["translation"] < 1e-12 and abs(e["scale_percent"]) < 1e-9
    assert metrics.is_success(e)


def test_scale_error_percent():
    true = sim.to_matrix(0.39, rot_z(0), np.zeros(3))
    est = sim.to_matrix(0.3939, rot_z(0), np.zeros(3))
    assert abs(metrics.transform_errors(est, true)["scale_percent"] - 1.0) < 1e-6


def test_check_points_are_independent_error():
    rng = np.random.default_rng(3)
    src = rng.uniform(-3, 3, (12, 3))
    true = make_true()
    dst = sim.apply(true, src) + rng.normal(scale=0.01, size=(12, 3))
    s, r, t = sim.umeyama(src[:6], dst[:6])           # fit uses only the first six
    out = metrics.check_point_errors(sim.to_matrix(s, r, t), src[6:], dst[6:])
    assert out["rmse"] > 0 and len(out["errors"]) == 6
