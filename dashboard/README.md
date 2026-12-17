# CEC201 — LiDAR Model Update Dashboard

A simple, deployable 3D dashboard for the CEC201 term project **Updating a LiDAR 3D Model Using Camera Images**. The dashboard reads and displays a `.ply` point cloud, shows point statistics and lets examiners inspect the geometry by orbiting, zooming, panning, and saving a screenshot.

No Python/Node/server is required to use the viewer. It has **no external dependencies** and runs in the browser using WebGL. The dashboard does not upload point-cloud files to any API.

## 1. Add your final file

1. Find your **actual FINAL merged LiDAR + reconstructed geometry** `.ply` file. Do not confuse `chair_room_aligned_candidate.ply` (aligned reconstruction only) with the verified merged output.
2. Copy it to `data/final_merged_cloud.ply` (exact spelling).
3. Open `config.js` and fill in `teamNumber`.
4. Optionally put **real measured** registration RMSE and mean alignment error in `config.js`. Leave them `null` if unmeasured; do not make up numbers. Set `units` to the correct coordinate units.

When served from a website or a local HTTP server, the viewer will **automatically load** `data/final_merged_cloud.ply` so evaluators can see it without selecting a file.

If you don't yet have the final merged file, the dashboard still works: open the page and click **Load .PLY** (or drag a PLY into the viewer). **Important: selecting a file is temporary for that visitor's browser; it does not publish or save the file to your website.** For a public dashboard link with the model already visible, bundle it in `data/` and redeploy.

## 2. Test locally

Double-clicking `index.html` lets you manually load a PLY, but browsers block automatic local-file fetches. To test the *auto-load* feature, run from the dashboard directory:

```bash
python3 -m http.server 8000
```

Open http://localhost:8000 in a browser. A successful test shows the point count and rendered cloud without using the file-picker.

## 3. Publish a web link for submission

**Simplest: Netlify Drop (no coding required)**

1. Extract this ZIP on your computer.
2. Put `final_merged_cloud.ply` inside `data/` and edit `config.js`.
3. Visit https://app.netlify.com/drop and drag the **extracted dashboard folder** onto the page (not just the `.ply` file).
4. Open the URL Netlify provides. Confirm the dashboard displays your model and the point count.
5. Paste that dashboard URL into `00_FINAL_SUBMISSION/Submission_Links.txt`.

Be mindful of site upload/hosting limits: large raw `.ply` files might exceed them or render slowly. If necessary, include a **visualization-only downsampled copy** under `data/final_merged_cloud.ply`; keep the full verified result in your codebase ZIP. Do not present a visualization copy as the full-resolution output.

**Privacy/approval:** The course restricts datasets to approved inputs and prohibits public release of sensitive campus information. Confirm the final point cloud is approved for public hosting *before* deploying it. If public hosting is not permitted, ask your instructor about a restricted-access dashboard or an approved data-sharing method.

## 4. What the numbers mean

- Total points: all PLY vertices with finite XYZ coordinates, computed from the actual file.
- Displayed points: points rendered after regular-stride subsampling (if needed for performance).
- Model extent: XYZ bounding-box diagonal in **file coordinate units**; not automatically metres.
- Vertex colors: whether red/green/blue properties are present in the PLY.
- Registration RMSE and mean alignment error: values **only if you supply real measurements** in `config.js`.

The viewer displays standard Z-up 3D point-cloud coordinates as Y-up for convenient camera controls. It does **not** alter the source file or its original XYZ coordinates.

## 5. Controls

- Drag: orbit
- Mouse wheel: zoom
- Shift + drag: pan
- Fit/reset: camera returns to model overview
- Camera icon: save PNG screenshot
- Expand icon: fullscreen
- Point size: change how large each point appears

## 6. Files

```text
CEC201_LiDAR_Dashboard/
├── index.html                  # Dashboard HTML
├── styles.css                  # UI styling
├── app.js                      # Standalone PLY parser and WebGL 3D viewer
├── config.js                   # Team details and real validation metrics
├── data/
│   ├── README.md               # Model placement instructions
│   └── final_merged_cloud.ply  # ADD YOUR REAL FILE HERE (not included)
└── README.md
```

PLY support: ASCII, binary little-endian, and binary big-endian point clouds with scalar vertex properties and XYZ coordinates. RGB vertex colors are supported (uchar, float, or ushort). Variable-length vertex properties are not supported. This is a viewer, not a point-cloud registration/merging tool.

## 7. Submission note

The dashboard URL satisfies the *working application/dashboard link* format, provided you host and test it and it actually opens the final model. The remaining required report, slides, demo, Docker/codebase ZIP, and LLM prompt log links are separate deliverables per the course guidelines.
