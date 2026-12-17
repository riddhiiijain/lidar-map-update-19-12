"""Reproduce the six-corner baseline and measure it honestly.

NumPy only. Reads the correspondence JSON files, refits the similarity transform,
compares it with the archived matrix (if present), and reports:
  - the FITTING error (same points used to fit; optimistic),
  - the leave-one-out error (fit on five, predict the sixth; a first independent estimate).

Usage (from the repo root):
  python scripts/reproduce_baseline.py
  python scripts/reproduce_baseline.py --recon data/correspondences/reconstruction_six_corners.json \
      --lidar data/correspondences/lidar_six_corners.json --matrix reference/six_corner_transform.txt
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from lidar_update import similarity as sim  # noqa: E402


def load(path):
    return np.asarray(json.loads(Path(path).read_text())["coordinates"], dtype=float)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--recon", default=ROOT / "data/correspondences/reconstruction_six_corners.json")
    ap.add_argument("--lidar", default=ROOT / "data/correspondences/lidar_six_corners.json")
    ap.add_argument("--matrix", default=ROOT / "reference/six_corner_transform.txt")
    ap.add_argument("--out", default=ROOT / "results/baseline_metrics.json")
    args = ap.parse_args()

    a, b = load(args.recon), load(args.lidar)
    s, r, t = sim.umeyama(a, b)
    mat = sim.to_matrix(s, r, t)
    fit = sim.fit_errors(a, b)
    loo, loo_scales = sim.leave_one_out_errors(a, b)

    report = {
        "n_pairs": len(a),
        "scale": s,
        "fit_errors": fit.tolist(),
        "fit_rmse": sim.rmse(fit),
        "leave_one_out_errors": loo.tolist(),
        "leave_one_out_rmse": sim.rmse(loo),
        "leave_one_out_scales": loo_scales.tolist(),
        "units": "reference LiDAR coordinate units (metres NOT yet verified)",
        "note": "fit_rmse uses the fitted points; leave_one_out_rmse is the more honest number. "
                "Neither is a whole-room accuracy measurement.",
    }
    matrix_path = Path(args.matrix)
    if matrix_path.exists():
        saved = np.loadtxt(matrix_path)
        report["matches_archived_matrix"] = bool(np.allclose(saved, mat, rtol=1e-9, atol=1e-9))
        report["archived_matrix_scale"] = sim.scale_of(saved)
    else:
        report["matches_archived_matrix"] = None

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
