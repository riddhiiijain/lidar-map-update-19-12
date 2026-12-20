"""One function that runs the whole analysis on any two point clouds and returns plain data (JSON-ready).

    from lidar_update.pipeline import run_pipeline
    result = run_pipeline(lidar_xyz, recon_xyz)             # two (N, 3) arrays
    result = run_pipeline(lidar_xyz, recon_xyz, check_lidar=Lc, check_recon=Rc)   # + honest check-point errors

It chains the repo's own steps, unchanged:
  1. gravity-constrained search (scale, yaw, shift)         -> gravity_search.search
  2. ICP refinement + scale refinement, rank by overlap     -> gravity_search.refine_scale
  3. the best alignment is chosen by OVERLAP, never by check points
  4. change detection (what is new in the reconstruction)   -> same rules as scripts/change_detect.py
  5. plain-language summaries (accuracy, robustness, detectability)

Used by scripts/export_dashboard.py (full size, on your computer) and by the dashboard's "Reconstruct" page
(downsampled, inside the browser). Needs numpy + scipy only. Never modifies an input.
Units: the LiDAR frame, assumed metres.
"""
import sys
import time
from pathlib import Path

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

_HERE = Path(__file__).resolve().parent
for _p in (_HERE.parent.parent / "scripts", _HERE):          # plane_check / change_detect live in scripts/
    if _p.is_dir() and str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from lidar_update import gravity_search as g  # noqa: E402
from lidar_update import similarity as sim  # noqa: E402
import plane_check as pc  # noqa: E402
from change_detect import cluster  # noqa: E402


def _decompose(T):
    s = sim.scale_of(T)
    R = T[:3, :3] / s
    yaw = float(np.degrees(np.arctan2(R[1, 0], R[0, 0])))
    return {"scale": float(s), "yaw_deg": yaw, "translation": T[:3, 3].round(3).tolist()}


def _cloud_stats(P):
    lo, hi = np.percentile(P, [1, 99], axis=0)
    return {"points": int(len(P)), "min": P.min(0).round(2).tolist(), "max": P.max(0).round(2).tolist(),
            "extent_p1_p99": (hi - lo).round(2).tolist()}


def residual_summary(d):
    """d: distances (metres) from aligned reconstruction points to the nearest LiDAR point."""
    cm = d * 100
    edges = [0, 2, 4, 6, 8, 10, 15, 20, 30, 50, 100, 1e9]
    hist = np.histogram(cm, bins=edges)[0] / len(cm)
    labels = ["0-2", "2-4", "4-6", "6-8", "8-10", "10-15", "15-20", "20-30", "30-50", "50-100", ">100"]
    return {"median_cm": float(np.median(cm)), "mean_cm": float(cm.mean()), "p90_cm": float(np.percentile(cm, 90)),
            "p95_cm": float(np.percentile(cm, 95)),
            "within_5cm": float((cm < 5).mean()), "within_10cm": float((cm < 10).mean()),
            "within_20cm": float((cm < 20).mean()),
            "histogram": [{"bin_cm": l, "share": float(h)} for l, h in zip(labels, hist)]}


def detect_changes(L, R, floor, ceil, threshold=0.25, edge_margin=0.6, min_points=300):
    """Same rules as scripts/change_detect.py (added objects only). R must already be in the LiDAR frame."""
    d = cKDTree(L).query(R)[0]
    cell = 0.25
    lo = L[:, :2].min(0) - 1
    ij = np.floor((L[:, :2] - lo) / cell).astype(int)
    occ = np.zeros(ij.max(0) + 2, bool)
    occ[ij[:, 0], ij[:, 1]] = True
    room = ndimage.binary_fill_holes(ndimage.binary_closing(occ, iterations=3))
    inner = ndimage.binary_erosion(room, iterations=int(round(edge_margin / cell)))
    rij = np.floor((R[:, :2] - lo) / cell).astype(int)
    ok = (rij >= 0).all(1) & (rij < inner.shape).all(1)
    inside = np.zeros(len(R), bool)
    inside[ok] = inner[rij[ok, 0], rij[ok, 1]]
    far = d > threshold
    cand = far & inside & (R[:, 2] > floor + 0.10) & (R[:, 2] < ceil - 0.15)
    rows, kmask = cluster(R[cand], d[cand], floor, min_points)
    flagged = np.zeros(len(R), bool)
    flagged[np.flatnonzero(cand)[kmask]] = True
    return {"threshold_m": threshold, "edge_margin_m": edge_margin, "min_points": min_points,
            "far_points": int(far.sum()), "candidate_points": int(cand.sum()),
            "far_share_outside_room_or_floor_ceiling": float(1 - cand.sum() / max(1, far.sum())),
            "clusters": [{"id": i, **{k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()}}
                         for i, r in enumerate(rows)]}, d, flagged


def run_pipeline(lidar, recon, check_lidar=None, check_recon=None, max_points=300000, scale_range=(0.34, 0.46),
                 scale_steps=7, plane_thr=0.1, yaw_step_deg=5.0, n_candidates=6, change_threshold=0.25,
                 min_cluster_points=300, change_sample=400000, seed=0, progress=None):
    """lidar, recon: (N, 3) arrays. check_*: optional (K, 3) matching landmark pairs (recon points in the
    ORIGINAL recon frame, i.e. the frame of the array you pass in). Returns a dict.

    scale_range is the plausible recon-to-metre scale. Default 0.34-0.46 suits the team's data (0.40).
    For other data set it to a bracket around the true scale, or (1, 1) with scale_steps=1 if recon is in metres.
    """
    def say(pct, msg):
        if progress:
            progress(pct, msg)

    t0 = time.time()
    rng = np.random.default_rng(seed)
    L = np.asarray(lidar, float)
    R = np.asarray(recon, float)
    L = L[np.isfinite(L).all(1)]
    R = R[np.isfinite(R).all(1)]
    out = {"inputs": {"lidar": _cloud_stats(L), "recon": _cloud_stats(R)}, "warnings": []}
    if len(L) < 5000 or len(R) < 5000:
        raise ValueError("Need at least 5,000 points in each cloud.")
    lo, hi = np.percentile(R, [1, 99], axis=0)
    R = R[np.all((R > lo - 0.5) & (R < hi + 0.5), axis=1)]
    Ls = L[rng.choice(len(L), min(max_points, len(L)), replace=False)]
    Rs = R[rng.choice(len(R), min(max_points, len(R)), replace=False)]
    out["inputs"]["used_for_search"] = {"lidar": int(len(Ls)), "recon": int(len(Rs))}

    say(5, "Finding the floor, walls and ceiling in the reconstruction")
    planes = pc.merge_duplicates(pc.ransac_planes(pc.voxel(Rs, plane_thr), plane_thr), max_offset=4 * plane_thr)
    if not planes:
        raise ValueError("No flat surfaces found; this method needs a room with floor and walls.")
    ups = g.up_candidates([p["n"] for p in planes[:8]])
    out["planes"] = {"found": len(planes), "up_hypotheses": len(ups),
                     "top": [{"points": p["count"], "kind": pc.describe(p)[0]} for p in planes[:8]]}

    say(15, "Searching scale, rotation and shift (FFT cross-correlation)")
    found = g.search(Ls, Rs, ups, np.linspace(scale_range[0], scale_range[1], scale_steps),
                     yaw_step_deg=yaw_step_deg, top_k=60, seed=seed)
    cands = g.distinct(found, n_candidates)
    out["search"] = {"hypotheses_scored": len(found), "distinct_candidates": len(cands)}

    refined = []
    for i, h in enumerate(cands, 1):
        say(35 + 35 * i / len(cands), f"Refining candidate {i} of {len(cands)} with ICP")
        refined.append(g.refine_scale(Ls, Rs, h, seed=seed))
    ranked = sorted(refined, key=lambda r: -r["inlier_frac"])

    have_checks = check_lidar is not None and check_recon is not None and len(check_lidar) >= 1
    if have_checks:
        Lc, Rc = np.asarray(check_lidar, float), np.asarray(check_recon, float)
    cands_out = []
    for rank, r in enumerate(ranked, 1):
        T = r["T"]
        row = {"rank": rank, "scale": float(r["scale"]), "overlap": float(r["inlier_frac"]),
               "median_to_lidar_cm": float(r["median_cm"]), "transform": T.tolist(), **_decompose(T)}
        if have_checks:
            e = np.linalg.norm(sim.apply(T, Rc) - Lc, axis=1) * 100
            row.update({"check_errors_cm": e.round(1).tolist(), "check_mean_cm": float(e.mean()),
                        "check_max_cm": float(e.max())})
        cands_out.append(row)
    out["candidates"] = cands_out
    best = cands_out[0]
    Tb = np.array(best["transform"])

    # robustness: how different is the runner-up, and does it fit almost as well?
    others = [c for c in cands_out[1:] if abs(c["scale"] / best["scale"] - 1) > 0.01
              or np.linalg.norm(np.array(c["transform"])[:3, 3] - Tb[:3, 3]) > 0.05]   # a materially different alignment
    if others:
        sec = others[0]
        Ts = np.array(sec["transform"])
        gap = float(np.linalg.norm(Tb[:3, 3] - Ts[:3, 3]))
        out["robustness"] = {"overlap_gap": best["overlap"] - sec["overlap"], "runner_up_scale": sec["scale"],
                             "runner_up_overlap": sec["overlap"], "runner_up_translation_gap_m": gap,
                             "runner_up_scale_diff_pct": 100 * (sec["scale"] / best["scale"] - 1),
                             "n_different_within_1pct_overlap": int(sum(c["overlap"] > best["overlap"] - 0.01 for c in others)),
                             "verdict": ("clear winner" if best["overlap"] - sec["overlap"] > 0.01
                                         else "near tie: the runner-up fits almost as well; check with landmarks")}
        if out["robustness"]["verdict"].startswith("near") and not have_checks:
            out["warnings"].append("The top two alignments fit almost equally well; without check points you cannot tell which is right.")
    out["scale_sensitivity"] = [{"rank": c["rank"], "scale": c["scale"], "overlap": c["overlap"]} for c in cands_out]

    say(75, "Measuring alignment quality over the whole cloud")
    Rall = sim.apply(Tb, R)
    floor = g.floor_height(L)
    ceil = float(np.percentile(L[:, 2], 99))
    n_chg = len(Rall) if not change_sample else min(change_sample, len(Rall))
    sub = np.arange(len(Rall)) if n_chg == len(Rall) else rng.choice(len(Rall), n_chg, replace=False)
    frac = len(sub) / len(Rall)                       # sampling thins every cluster, so scale the point minimum too
    chg, d_sub, flagged = detect_changes(L, Rall[sub], floor, ceil, change_threshold, 0.6,
                                         max(30, int(round(min_cluster_points * frac))))
    chg["min_points_full_cloud_equivalent"] = min_cluster_points
    chg["sampling_fraction"] = round(frac, 3)
    if frac < 0.5:
        out["warnings"].append(f"Change detection looked at a {frac * 100:.0f} % sample of the reconstruction, so small clusters may be missing. "
                               "Use --change-sample 0 to check every point (slower).")
    res = residual_summary(d_sub)
    out["alignment"] = {"chosen": {k: v for k, v in best.items() if k != "transform"}, "transform": best["transform"],
                        "residuals": res, "floor_z": floor, "ceiling_z": ceil,
                        "room_height_m": ceil - floor}
    if have_checks:
        out["checkpoints"] = {"n": int(len(Lc)), "errors_cm": best["check_errors_cm"], "mean_cm": best["check_mean_cm"],
                              "max_cm": best["check_max_cm"],
                              "note": "These landmarks were never used to compute the alignment, so these are the honest accuracy numbers."}
    else:
        out["warnings"].append("No check points supplied: accuracy is judged only by overlap and residual distances to the LiDAR, "
                               "which can look good even if the alignment slid along a wall.")

    say(88, "Looking for what is new in the reconstruction")
    # worst-case alignment error guides what a believable change is
    # rule of thumb: 4 x the median distance, or the worst landmark error if larger, never below 20 cm
    trust = max(20.0, float(np.ceil(4 * res["median_cm"])), round(best["check_max_cm"]) if have_checks else 0.0)
    chg["detectability"] = {"median_error_cm": res["median_cm"], "worst_landmark_error_cm": best.get("check_max_cm"),
                            "smallest_trustworthy_change_cm": float(trust),
                            "rule": "4 x median distance, or the worst landmark error if larger, never below 20 cm (a rule of thumb, not a measured limit)"}
    for c in chg["clusters"]:
        c["status"] = "unreviewed"
        c["n_full_equiv"] = int(round(c["n"] / frac))
    out["changes"] = chg

    # picture data for maps (small)
    ms = rng.choice(len(L), min(6000, len(L)), replace=False)
    fl = Rall[sub][flagged]
    out["map"] = {"lidar_xy": L[ms, :2].round(2).tolist(),
                  "flagged_xy": fl[rng.choice(len(fl), min(3000, len(fl)), replace=False), :2].round(2).tolist() if len(fl) else []}
    out["timing_s"] = round(time.time() - t0, 1)
    say(100, "Done")
    return out
