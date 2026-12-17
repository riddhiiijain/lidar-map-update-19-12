"""Experimental scale-aware room registration. Never modifies or merges inputs.

Requires: pip install open3d numpy
Outputs are alignment candidates requiring independent validation.
Distances and voxel sizes use the target LiDAR's coordinate units.
"""
import argparse
import copy
import json
from pathlib import Path

import numpy as np
import open3d as o3d

reg = o3d.pipelines.registration


def read_cloud(path):
    cloud = o3d.io.read_point_cloud(str(path), remove_nan_points=True,
                                    remove_infinite_points=True)
    if len(cloud.points) < 100:
        raise ValueError(f"Too few points loaded from {path}. Check the PLY import.")
    cloud.remove_duplicated_points()
    return cloud


def prepare(cloud, voxel):
    down = cloud.voxel_down_sample(voxel)
    if len(down.points) < 100 or len(down.points) > 300000:
        raise ValueError(f"Working cloud has {len(down.points)} points; "
                         "adjust voxel size or scale range (expected 100–300000).")
    down, _ = down.remove_statistical_outlier(nb_neighbors=20, std_ratio=2.5)
    down.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(
        radius=2 * voxel, max_nn=30))
    # Deliberately no assumption that sensor-facing normals are available.
    features = reg.compute_fpfh_feature(down,
        o3d.geometry.KDTreeSearchParamHybrid(radius=5 * voxel, max_nn=100))
    return down, features


def scale_of(matrix):
    return float(np.cbrt(np.linalg.det(matrix[:3, :3])))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', required=True, help='Full new reconstruction')
    parser.add_argument('--target', required=True, help='Old LiDAR, relevant room')
    parser.add_argument('--source-background', help='Optional background subset in exactly the source coordinate system')
    parser.add_argument('--min-scale', type=float, required=True)
    parser.add_argument('--max-scale', type=float, required=True)
    parser.add_argument('--scale-steps', type=int, default=9)
    parser.add_argument('--voxel', type=float, default=0.05)
    parser.add_argument('--restarts', type=int, default=3)
    parser.add_argument('--iterations', type=int, default=100000)
    parser.add_argument('--out', default='alignment_output')
    parser.add_argument('--show', action='store_true')
    args = parser.parse_args()
    if not (0 < args.min_scale <= args.max_scale and args.voxel > 0
            and args.scale_steps >= 2 and args.restarts >= 1):
        parser.error('Invalid scale range, voxel size, or search counts')
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=False)  # Never overwrite an earlier run.
    source = read_cloud(args.source)
    target = read_cloud(args.target)
    background = read_cloud(args.source_background) if args.source_background else copy.deepcopy(source)
    print(f'Loaded source={len(source.points)}, target={len(target.points)}, '
          f'registration source={len(background.points)}', flush=True)
    # Work near the origin for numerical stability; restore target coordinates.
    source_center = background.get_center()
    target_center = target.get_center()
    background.translate(-source_center)
    target.translate(-target_center)
    target_down, target_features = prepare(target, args.voxel)
    threshold = 1.5 * args.voxel
    candidates = []
    for index, scale in enumerate(np.geomspace(args.min_scale, args.max_scale, args.scale_steps)):
        trial = copy.deepcopy(background).scale(float(scale), center=(0, 0, 0))
        try:
            source_down, features = prepare(trial, args.voxel)
        except ValueError as error:
            print(f'Skipping scale {scale:.6g}: {error}', flush=True)
            continue
        for attempt in range(args.restarts):
            o3d.utility.random.seed(1000 + index * args.restarts + attempt)
            result = reg.registration_ransac_based_on_feature_matching(
                source_down, target_down, features, target_features, True,
                threshold, reg.TransformationEstimationPointToPoint(True), 4,
                [reg.CorrespondenceCheckerBasedOnEdgeLength(0.8),
                 reg.CorrespondenceCheckerBasedOnDistance(threshold)],
                reg.RANSACConvergenceCriteria(args.iterations, 0.999))
            total_scale = float(scale) * scale_of(result.transformation)
            print(f'scale guess={scale:.6g}, trial={attempt + 1}, '
                  f'fitness={result.fitness:.3f}, rmse={result.inlier_rmse:.5g}, '
                  f'fitted scale={total_scale:.6g}', flush=True)
            if (result.fitness <= 0 or not np.isfinite(result.transformation).all()
                    or not args.min_scale <= total_scale <= args.max_scale):
                continue
            centered_transform = result.transformation.copy()
            centered_transform[:3, :3] *= scale
            candidates.append(dict(fitness=float(result.fitness),
                rmse=float(result.inlier_rmse), scale=total_scale,
                transform=centered_transform))
    if not candidates:
        raise RuntimeError('No candidate found. Do not merge. Inspect coverage, scale range, texture and geometry.')
    candidates.sort(key=lambda c: (-c['fitness'], c['rmse']))
    # Refine several candidates rather than trusting one global match.
    refined = []
    for candidate in candidates[:5]:
        transform = candidate['transform'].copy()
        moved = copy.deepcopy(background).transform(transform)
        for voxel in (args.voxel, args.voxel / 2):
            a = moved.voxel_down_sample(voxel)
            b = target.voxel_down_sample(voxel)
            b.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(
                radius=2 * voxel, max_nn=30))
            icp = reg.registration_icp(a, b, 1.5 * voxel, np.eye(4),
                reg.TransformationEstimationPointToPlane(reg.TukeyLoss(k=voxel)),
                reg.ICPConvergenceCriteria(max_iteration=50))
            moved.transform(icp.transformation)
            transform = icp.transformation @ transform
        evaluation_source = moved.voxel_down_sample(args.voxel)
        distances = np.asarray(evaluation_source.compute_point_cloud_distance(target_down))
        fitness = float(np.mean(distances < threshold))
        matches = distances[distances < threshold]
        rmse = float(np.sqrt(np.mean(matches ** 2))) if len(matches) else None
        original_transform = transform.copy()
        original_transform[:3, 3] = target_center + transform[:3, 3] - transform[:3, :3] @ source_center
        refined.append(dict(fitness=fitness, rmse=rmse,
            median_all_points_distance=float(np.median(distances)),
            scale=scale_of(original_transform), transform=original_transform))
    refined.sort(key=lambda c: (-c['fitness'], c['rmse'] if c['rmse'] is not None else float('inf')))
    best = refined[0]
    np.savetxt(out / 'transform_source_to_lidar.txt', best['transform'], fmt='%.12g')
    aligned = copy.deepcopy(source).transform(best['transform'])
    if not o3d.io.write_point_cloud(str(out / 'new_scene_aligned_candidate.ply'), aligned):
        raise RuntimeError('Could not save aligned cloud')
    # Same local offset for both preview files; retain precision in viewers.
    preview_source = copy.deepcopy(aligned).translate(-target_center).voxel_down_sample(args.voxel)
    preview_source.paint_uniform_color([1.0, 0.35, 0.05])
    preview_target = copy.deepcopy(target_down).paint_uniform_color([0.1, 0.65, 1.0])
    o3d.io.write_point_cloud(str(out / 'preview_new_orange.ply'), preview_source)
    o3d.io.write_point_cloud(str(out / 'preview_lidar_blue.ply'), preview_target)
    report = {'status': 'UNVALIDATED_CANDIDATE_NOT_FOR_AUTOMATIC_MERGING',
        'source': str(Path(args.source).resolve()), 'target': str(Path(args.target).resolve()),
        'source_background_supplied': bool(args.source_background),
        'voxel_in_target_units': args.voxel, 'inlier_distance_threshold': threshold,
        'preview_offset_subtracted': target_center.tolist(),
        'note': 'Fitness measures source coverage, not correctness. Repeated structures or a floor can yield false matches. Validate spatially distributed unchanged landmarks.',
        'candidates': [{**c, 'transform': c['transform'].tolist()} for c in refined]}
    (out / 'report.json').write_text(json.dumps(report, indent=2))
    print(f'Saved unvalidated candidate in {out}. No LiDAR points changed or merged.', flush=True)
    if args.show:
        o3d.visualization.draw_geometries([preview_target, preview_source],
            window_name='Candidate: LiDAR blue, new scene orange')


if __name__ == '__main__':
    main()
