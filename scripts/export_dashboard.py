"""Run the whole analysis on two point clouds and write ONE json file the dashboard can load.

  python scripts/export_dashboard.py --lidar "Photogrammetry Lab.ply" --recon chair_room_dense.ply
  python scripts/export_dashboard.py --lidar work/lidar_xyz.npy --recon work/recon_original_xyz.npy --with-team-checks

Then, in the dashboard's "Reconstruct" section, choose "Load a finished run" and pick results/dashboard_run.json.
Use this for full-size files (millions of points): it runs on your computer, not in the browser.

Inputs: .ply (OpenMVS list properties handled), .npy (N x 3), .xyz / .txt / .csv (x y z per line).
--with-team-checks uses the five check-point pairs in data/ (only valid for the team's own clouds).
For your own data give landmarks with --check-lidar and --check-recon (JSON {"coordinates": [[x,y,z], ...]}, same order).
Pick landmarks you did NOT use for anything else; they are what makes the accuracy figure honest.
Nothing here modifies an input. Output goes to results/dashboard_run.json.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))
from lidar_update import config as cfg_mod  # noqa: E402
from lidar_update import plyio  # noqa: E402
from lidar_update.pipeline import run_pipeline  # noqa: E402


def load_xyz(path):
    p = Path(path)
    if not p.is_file():
        raise SystemExit(f"File not found: {p}")
    s = p.suffix.lower()
    if s == ".npy":
        return np.load(p).astype(float)[:, :3]
    if s == ".ply":
        return plyio.xyz_of(plyio.read_vertices(p)).astype(float)
    return np.loadtxt(p, delimiter=None if s != ".csv" else ",", usecols=(0, 1, 2), comments="#", ndmin=2)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--lidar", required=True)
    ap.add_argument("--recon", required=True)
    ap.add_argument("--min-scale", type=float, default=0.34)
    ap.add_argument("--max-scale", type=float, default=0.46)
    ap.add_argument("--scale-steps", type=int, default=7)
    ap.add_argument("--max-points", type=int, default=300000, help="points per cloud used for the alignment search")
    ap.add_argument("--change-sample", type=int, default=400000, help="reconstruction points checked for changes; 0 = every point (slower, finds small clusters)")
    ap.add_argument("--with-team-checks", action="store_true")
    ap.add_argument("--check-lidar", help="JSON {\"coordinates\": [[x,y,z],...]} landmarks picked in the LiDAR (optional)")
    ap.add_argument("--check-recon", help="same landmarks, same order, picked in the reconstruction file you pass in --recon")
    ap.add_argument("--out", default=str(ROOT / "results" / "dashboard_run.json"))
    a = ap.parse_args()

    L, R = load_xyz(a.lidar), load_xyz(a.recon)
    Lc = Rc = None
    if a.with_team_checks:
        cfg = cfg_mod.load()
        used = cfg["check_pairs_used"]
        corr = ROOT / "data" / "correspondences"
        Lc = np.array(json.load(open(corr / "lidar_check_points.json"))["coordinates"])[used]
        Ra = np.array(json.load(open(corr / "reconstruction_check_points.json"))["coordinates"])[used]
        Rc = (np.linalg.inv(cfg["original_to_aligned"]) @ np.c_[Ra, np.ones(len(Ra))].T).T[:, :3]
    if a.check_lidar and a.check_recon:
        Lc = np.array(json.load(open(a.check_lidar))["coordinates"], float)
        Rc = np.array(json.load(open(a.check_recon))["coordinates"], float)
        if Lc.shape != Rc.shape:
            raise SystemExit("The two check-point files must hold the same number of points.")
    res = run_pipeline(L, R, Lc, Rc, max_points=a.max_points, change_sample=a.change_sample or None, scale_range=(a.min_scale, a.max_scale),
                       scale_steps=a.scale_steps, progress=lambda p, m: print(f"{p:3.0f}%  {m}", flush=True))
    res["source"] = {"lidar_file": Path(a.lidar).name, "recon_file": Path(a.recon).name, "mode": "full-size run on your computer"}
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    json.dump(res, open(a.out, "w"))
    print(f"Wrote {a.out}  ({res['timing_s']} s)")


if __name__ == "__main__":
    main()
