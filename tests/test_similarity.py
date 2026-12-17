import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from lidar_update import similarity as sim  # noqa: E402


def random_rotation(rng):
    q, _ = np.linalg.qr(rng.normal(size=(3, 3)))
    if np.linalg.det(q) < 0:
        q[:, 0] *= -1
    return q


def make_pair(seed=0, n=50, scale=0.39, noise=0.0):
    rng = np.random.default_rng(seed)
    src = rng.uniform(-5, 5, size=(n, 3))
    rot = random_rotation(rng)
    trans = rng.uniform(-3, 3, size=3)
    dst = scale * src @ rot.T + trans + rng.normal(scale=noise, size=(n, 3))
    return src, dst, scale, rot, trans


def test_recovers_exact_transform():
    src, dst, scale, rot, trans = make_pair()
    s, r, t = sim.umeyama(src, dst)
    assert s == pytest.approx(scale, rel=1e-10)
    assert np.allclose(r, rot, atol=1e-10)
    assert np.allclose(t, trans, atol=1e-10)


def test_rotation_is_proper():
    src, dst, *_ = make_pair(seed=3)
    _, r, _ = sim.umeyama(src, dst)
    assert np.linalg.det(r) == pytest.approx(1.0)
    assert np.allclose(r @ r.T, np.eye(3), atol=1e-10)


def test_kabsch_without_scale():
    src, dst, _, rot, trans = make_pair(scale=1.0, seed=4)
    s, r, t = sim.umeyama(src, dst, with_scale=False)
    assert s == 1.0
    assert np.allclose(r, rot, atol=1e-10)
    assert np.allclose(t, trans, atol=1e-10)


def test_noise_gives_small_error():
    src, dst, scale, *_ = make_pair(seed=5, noise=0.01)
    s, _, _ = sim.umeyama(src, dst)
    assert s == pytest.approx(scale, rel=0.01)
    assert sim.rmse(sim.fit_errors(src, dst)) < 0.05


def test_matrix_round_trip_and_scale():
    src, dst, scale, *_ = make_pair(seed=6)
    s, r, t = sim.umeyama(src, dst)
    mat = sim.to_matrix(s, r, t)
    assert np.allclose(sim.apply(mat, src), dst, atol=1e-9)
    assert sim.scale_of(mat) == pytest.approx(scale, rel=1e-10)


def test_leave_one_out_is_not_smaller_than_fit_on_noisy_data():
    src, dst, *_ = make_pair(seed=7, n=8, noise=0.05)
    fit = sim.rmse(sim.fit_errors(src, dst))
    loo, _ = sim.leave_one_out_errors(src, dst)
    assert sim.rmse(loo) >= fit


def test_rejects_collinear_and_bad_shapes():
    line = np.outer(np.arange(5.0), [1, 2, 3])
    with pytest.raises(ValueError):
        sim.umeyama(line, line)
    with pytest.raises(ValueError):
        sim.umeyama(np.zeros((4, 2)), np.zeros((4, 2)))
    with pytest.raises(ValueError):
        sim.umeyama(np.zeros((2, 3)), np.zeros((2, 3)))
