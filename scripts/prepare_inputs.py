"""Turn the original team files into the inputs the other scripts use. Run this FIRST. Never modifies inputs.

  python scripts/prepare_inputs.py --lidar "Photogrammetry Lab.ply" --recon chair_room_dense.ply [--aligned chair_room_aligned_candidate.ply]

Writes into work/ (git-ignored):
  lidar_xyz.npy                 LiDAR points (float32, N x 3)
  chair_room_dense_slim.ply     the reconstruction without OpenMVS' per-point lists (opens in CloudCompare/Open3D)
  recon_original_xyz.npy        reconstruction points in the ORIGINAL frame (N x 3)
  recon_aligned_xyz.npy         only if --aligned is given: points of the team's aligned file
"""
import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from lidar_update import plyio  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--lidar", required=True)
    ap.add_argument("--recon", required=True)
    ap.add_argument("--aligned", help="optional: chair_room_aligned_candidate.ply (Open3D-written, 51-byte records)")
    ap.add_argument("--out", default="work")
    a = ap.parse_args()
    for f in (a.lidar, a.recon) + ((a.aligned,) if a.aligned else ()):
        if not Path(f).is_file():
            raise SystemExit(f"File not found: {f}")
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)

    L = plyio.read_vertices(a.lidar)
    np.save(out / "lidar_xyz.npy", plyio.xyz_of(L))
    print(f"LiDAR: {len(L)} points -> {out / 'lidar_xyz.npy'}")

    print("Reading the reconstruction (variable-length lists make this take a minute)...")
    R = plyio.read_vertices(a.recon)
    plyio.write_slim_ply(out / "chair_room_dense_slim.ply", R)
    np.save(out / "recon_original_xyz.npy", plyio.xyz_of(R))
    print(f"Reconstruction: {len(R)} points -> {out / 'chair_room_dense_slim.ply'} and recon_original_xyz.npy")

    if a.aligned:
        import plane_check
        P = plane_check.read_aligned_candidate(a.aligned, count=len(R))
        np.save(out / "recon_aligned_xyz.npy", P.astype(np.float32))
        print(f"Aligned file: {len(P)} points -> {out / 'recon_aligned_xyz.npy'}")


if __name__ == "__main__":
    main()
