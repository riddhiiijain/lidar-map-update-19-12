# Script audit (Step 0)

One paragraph per script: what it does and why it exists. Items marked **YOU TO CONFIRM** are things only the team can verify. Close each gap by learning the matching concept before building on the script.

## src/lidar_update/similarity.py (new, this repo)
Implements the Umeyama (1991) least-squares similarity transform: given matched 3D points, it finds the scale, rotation and translation that best map the source onto the target (with scale switched off it is the Kabsch algorithm). It also provides fitting errors and a leave-one-out error. It exists because the team's original scripts contained this maths inline and untested; here it is separate and covered by unit tests on synthetic data with a known answer. Concepts to master: SVD, why the determinant correction avoids reflections, and how Umeyama's scale term is computed.

## src/registration/align_six_corners.py (portable copy of the original)
Reads six hand-picked corner points from the photogrammetry reconstruction and six matching points from the LiDAR, solves the similarity transform, prints the scale and per-corner errors, applies it to the whole reconstruction, saves the matrix and the aligned cloud, and can open a preview. It is the team's manual registration and the baseline this project aims to replace with an automatic method. The original asked for `reconstruction_four_corners.json` and used the original author's file paths; this copy takes paths as arguments. Its printed RMSE is a fitting error, because it is measured at the same six points that determined the transform, so it does not show how accurate the alignment is elsewhere.

## src/registration/register_room.py (original, unmodified)
An experimental automatic registration. It tries several scale guesses, down-samples both clouds, computes FPFH features, finds a global alignment with RANSAC (scaling allowed), and refines the best candidates with point-to-plane ICP using a robust Tukey loss, then ranks candidates by the fraction of source points near the LiDAR. It exists to replace hand-picked points, which is the core of the project. Its own report states that fitness measures coverage, not correctness, that repeated structure or a flat floor can give false matches, and that the output must be validated at independent landmarks. **YOU TO CONFIRM:** whether it was ever run on the real room, with which arguments, and what it produced; no saved output was found in the submission.

## src/merging/merge_point_clouds.py (original, unmodified)
Loads the LiDAR cloud and the aligned reconstruction, paints either one a uniform colour if it has no colours, concatenates them and saves the result. It is plain concatenation: nothing is compared, filtered or removed, so it merges and does not detect what changed. It produces 8,954,152 points, while the two "final" files in the submission have 8,269,201. **YOU TO CONFIRM:** which clipping or filtering produced the smaller files.

## scripts/reproduce_baseline.py (new, this repo)
Refits the six-corner transform from the correspondence JSON files, checks it against the archived matrix, and reports both the fitting error and a leave-one-out error (fit on five points, predict the sixth). It exists to turn the manual method into a measured baseline that any later automatic pipeline can be compared against.

## dashboard/ (original, unmodified)
A dependency-free browser viewer (index.html, app.js, styles.css, config.js) that loads a PLY file, shows point counts and extent, and lets viewers orbit and screenshot it. It was deployed on Netlify for the course submission. It displays results and does not affect the science. Check the course rules on public hosting of campus data before publishing anything from it.

## Open questions only the team can answer
1. Where did the figure 0.0368 come from, and what units and points was it computed on?
2. ~~Are the LiDAR coordinates in metres?~~ Very likely yes (see `docs/FINDINGS.md`); confirm with one measured object.
3. Was the earlier "chair placed elsewhere" alignment used for the final map, or the six-corner one?
4. How were the 8,269,201-point "final" files produced from the 8,954,152-point merge? (They are byte-identical to each other: `Final_Result_Unclipped.ply` and `Final_Results_clipped.ply`.)
5. 259 images are packaged, while parts of the movie show 216. Which set built the final reconstruction?
