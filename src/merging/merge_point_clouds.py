
from pathlib import Path
import open3d as o3d

root = Path(__file__).resolve().parents[2]

lidar_path = root / "data/lidar/Photogrammetry Lab.ply"
aligned_path = root / "outputs/alignment/chair_room_aligned_candidate.ply"
output_path = root / "outputs/merged/final_merged_cloud.ply"

lidar = o3d.io.read_point_cloud(str(lidar_path))
aligned = o3d.io.read_point_cloud(str(aligned_path))

if lidar.is_empty() or aligned.is_empty():
    raise RuntimeError("One or both point clouds are empty.")

print("LiDAR points:", len(lidar.points))
print("Reconstruction points:", len(aligned.points))

if not lidar.has_colors():
    lidar.paint_uniform_color([0.1, 0.65, 1.0])

if not aligned.has_colors():
    aligned.paint_uniform_color([1.0, 0.35, 0.05])

merged = lidar + aligned

output_path.parent.mkdir(parents=True, exist_ok=True)

success = o3d.io.write_point_cloud(
    str(output_path),
    merged,
    write_ascii=False
)

if not success:
    raise RuntimeError("Failed to save merged point cloud.")

print("Total merged points:", len(merged.points))
print("Saved to:", output_path)
