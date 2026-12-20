# Dashboard (LiDAR analysis studio)

One self-contained web page: `index.html`. Open it by double-clicking it (needs internet for the d3 chart library and fonts).

What it does
- **Reconstruct**: drop in your LiDAR and reconstruction files, it checks them in the browser (nothing is uploaded) and writes the command for `scripts/export_dashboard.py`. Load the resulting `results/dashboard_run.json` to see accuracy, candidate alignments, change clusters, detectability.
- **Project results**, **Explore data** (upload CSV/TSV/JSON), **Ask the data**, **Report** (quick summary; the Claude-written parts only work inside Claude).

Notes
- The page contains an embedded example run of the team's data (cluster positions, errors, a 6,000-point LiDAR sample). Check with your teammates and instructor before making this repository public.
- The page does not run the alignment itself; the repository code does (about 4-7 minutes on the team's data).
