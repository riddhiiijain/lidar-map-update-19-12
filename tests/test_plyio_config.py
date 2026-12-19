"""Tests for the PLY reader (including OpenMVS-style variable-length lists) and the shared config."""
import struct
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
from lidar_update import config, plyio  # noqa: E402


def _write_mvs_like(path, rows):
    hdr = ("ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float32 x\nproperty float32 y\n"
           "property float32 z\nproperty uint8 red\nproperty uint8 green\nproperty uint8 blue\nproperty float32 nx\n"
           "property float32 ny\nproperty float32 nz\nproperty list uint8 uint32 view_indices\n"
           "property list uint8 float32 view_weights\nend_header\n" % len(rows))
    with open(path, "wb") as fh:
        fh.write(hdr.encode())
        for r in rows:
            fh.write(struct.pack("<fffBBBfff", *r["p"], *r["c"], *r["n"]))
            fh.write(struct.pack("<B", len(r["v"])) + b"".join(struct.pack("<I", v) for v in r["v"]))
            fh.write(struct.pack("<B", len(r["w"])) + b"".join(struct.pack("<f", w) for w in r["w"]))


def test_reads_points_despite_variable_lists(tmp_path):
    rows = [dict(p=(1, 2, 3), c=(10, 20, 30), n=(0, 0, 1), v=[5, 6, 7], w=[.1, .2, .3]),
            dict(p=(4, 5, 6), c=(40, 50, 60), n=(0, 1, 0), v=[], w=[]),
            dict(p=(7, 8, 9), c=(70, 80, 90), n=(1, 0, 0), v=[9], w=[.9])]
    f = tmp_path / "mvs.ply"
    _write_mvs_like(f, rows)
    v = plyio.read_vertices(f)
    assert np.allclose(plyio.xyz_of(v), [[1, 2, 3], [4, 5, 6], [7, 8, 9]])
    assert v["red"].tolist() == [10, 40, 70]
    slim = tmp_path / "slim.ply"
    plyio.write_slim_ply(slim, v)
    v2 = plyio.read_vertices(slim)
    assert np.allclose(plyio.xyz_of(v2), plyio.xyz_of(v)) and v2["nz"].tolist() == [1, 0, 0]


def test_plain_ply_and_wrong_format(tmp_path):
    f = tmp_path / "plain.ply"
    hdr = "ply\nformat binary_little_endian 1.0\nelement vertex 2\nproperty float x\nproperty float y\nproperty float z\nend_header\n"
    f.write_bytes(hdr.encode() + np.array([[0, 1, 2], [3, 4, 5]], "<f4").tobytes())
    assert np.allclose(plyio.xyz_of(plyio.read_vertices(f)), [[0, 1, 2], [3, 4, 5]])
    g = tmp_path / "ascii.ply"
    g.write_text("ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nend_header\n1\n")
    try:
        plyio.read_vertices(g)
        assert False
    except ValueError:
        pass


def test_config_matrix_is_a_similarity_with_scale_about_0_4():
    cfg = config.load()
    M = cfg["original_to_aligned"]
    A = M[:3, :3]
    s = np.cbrt(np.linalg.det(A))
    assert abs(s - 0.3997) < 1e-3
    assert np.allclose(A / s @ (A / s).T, np.eye(3), atol=1e-3)
    assert cfg["check_pairs_used"] == [0, 1, 2, 3, 6]
