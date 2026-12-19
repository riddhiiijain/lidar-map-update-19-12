# Results summary: updating a LiDAR map with phone photogrammetry

Status as of 2026-12-19. One room, one LiDAR scan, one phone-photo reconstruction. Everything below comes from
`docs/FINDINGS.md` (the detailed log) and the files in `results/`.

## What was built
A pipeline that takes an old LiDAR map and a new reconstruction from phone photos, aligns the second to the first
without hand-picked corners, and reports what changed in the room. It uses known methods (plane fitting, FFT
correlation, ICP, connected-component clustering). Nothing here is a new algorithm; the contribution is a tested,
honestly benchmarked pipeline on a real scene.

## Results
| Part | Result | Confidence |
|---|---|---|
| Alignment, fully automatic | scale 0.399; median distance to LiDAR 6.2 cm over the room (team's manual alignment: 9.2 cm); 60 % of points within 10 cm | measured over about 6 M points |
| Alignment at picked landmarks | mean 9.3 cm over 5 pairs (manual: 4.7 cm); worst 24.8 cm at one wall edge | only 5 pairs; 4 of them are near the manual fit corners, which flatters the manual result, not the automatic one |
| Added objects | the chair and the moved stools were found as compact clusters | confirmed by the team's knowledge of the scene; no precision or recall number yet |
| Removed objects | NEGATIVE: every flagged spot (4 after filtering, 26 before) was a place the photos missed | this scene may contain no real removals, so the miss rate is unknown |
| Generality | one room only | not established |

## Method in plain words
1. Find "up" in the reconstruction from its biggest flat surfaces; the LiDAR already has z up.
2. Search for scale, turn angle and shift on a top-down picture of the walls, then refine each candidate with ICP.
3. Choose the candidate by how well it overlaps the LiDAR (not by the check points).
4. Compare the aligned reconstruction with the LiDAR; points more than 25 cm away, above the floor and away from
   the room outline, are grouped into compact clusters.

## What failed (and why it matters)
- Generic feature matching (FPFH + RANSAC) put the reconstruction metres away. In a plain, mostly flat room, the
  overlap score cannot tell a right placement from a wrong one. This is the reason for step 1 above.
- The ranking between candidate alignments is fragile: one with practically the same overlap score was 40 cm off.
- Removed-object detection produced only false alarms (see above).

## Limits
- Five landmark pairs from about three spots; a wall edge was about 25 cm off. The reconstruction's own walls are
  about 1.4 degrees from square, which no scaling and rotation can fix.
- Changes smaller than about 20 to 25 cm cannot be told apart from alignment error.
- One room. Claims about other rooms need other rooms.

## Honest one-line summary
A fully automatic pipeline that aligns phone-photo reconstructions to a LiDAR map to a median of about 6 cm and
finds added objects such as a chair and moved stools in one room; it is behind a manual alignment at some landmarks
and its removed-object detection did not work on this scene.

## Next steps that would change the conclusions
Two or three more rooms or scans; 10 or more landmark pairs spread over the room; a written list of true changes per
scene to score precision and recall; a better coverage test for removed objects; a comparison with an existing tool.
