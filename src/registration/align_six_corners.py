"""Manual six-corner similarity alignment (portable copy of the team's original script).

Differences from the archived version (the archived one is left untouched):
  - paths are arguments, not the original author's computer paths;
  - reads reconstruction_six_corners.json (the original asked for ..._four_corners.json);
  - the maths lives in lidar_update.similarity (unit tested);
  - the viewer only opens with --show, and an existing output file is never overwritten.

Usage:
  python src/registration/align_six_corners.py --reconstruction chair_room_dense.ply \
      --lidar "Photogrammetry Lab.ply" --out outputs/alignment
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
import open3d as o3d

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from lidar_update import similarity as sim  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--reconstruction", required=True, help="Full reconstruction PLY (source)")
    ap.add_argument("--lidar", required=True, help="Reference LiDAR PLY (target)")
    ap.add_argument("--recon-corners", default=ROOT / "data/correspondences/reconstruction_six_corners.json")
    ap.add_argument("--lidar-corners", default=ROOT / "data/correspondences/lidar_six_corners.json")
    ap.add_argument("--out", default=ROOT / "outputs/alignment")
    ap.add_argument("--show", action="store_true", help="Open a preview (LiDAR blue, reconstruction orange)")
    args = ap.parse_args()

    a = np.asarray(json.loads(Path(args.recon_corners).read_text())["coordinates"], dtype=float)
    b = np.asarray(json.loads(Path(args.lidar_corners).read_text())["coordinates"], dtype=float)
    if a.shape != (6, 3) or b.shape != (6, 3):
        raise ValueError("Both selection files must contain exactly six ordered XYZ points.")

    s, r, t = sim.umeyama(a, b)
    mat = sim.to_matrix(s, r, t)
    errors = sim.fit_errors(a, b)
    print(f"Scale: {s:.8f}")
    print("Corner fitting errors (LiDAR coordinate units):", np.round(errors, 4))
    print(f"Corner fitting RMSE: {sim.rmse(errors):.6f}  (a FITTING error, not an accuracy measurement)")

    new = o3d.io.read_point_cloud(str(args.reconstruction))
    room = o3d.io.read_point_cloud(str(args.lidar))
    if new.is_empty() or room.is_empty():
        raise ValueError("A cloud could not be loaded.")
    new.transform(mat)

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    ply = out / "chair_room_aligned_candidate.ply"
    txt = out / "six_corner_transform.txt"
    if ply.exists() or txt.exists():
        raise FileExistsError(f"Refusing to overwrite results in {out}; choose a new --out folder.")
    if not o3d.io.write_point_cloud(str(ply), new, write_ascii=False):
        raise RuntimeError("Could not save the aligned cloud")
    np.savetxt(txt, mat)
    print("Saved:", ply, "and", txt)

    if args.show:
        new_v = new.uniform_down_sample(10)
        room_v = room.uniform_down_sample(5)
        new_v.paint_uniform_color([1, .35, .05])
        room_v.paint_uniform_color([.1, .65, 1])
        o3d.visualization.draw_geometries([room_v, new_v], window_name="Six-corner preview")


if __name__ == "__main__":
    main()
