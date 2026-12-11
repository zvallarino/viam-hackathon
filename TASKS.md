# Task list: dentist robot abilities

Tick a box when its test passes on Den-Bot, and record the run in `QC.md`. Each ability gets its own `run` check.
Scene facts (from `scripts/gen_scene.py`, 3x scale):
- 16 teeth, `tooth_17` through `tooth_32`.
- The smallest gap is 5.4 mm (`tooth_22`/`tooth_23`).
- `tooth_24` is black (cavity). `tooth_20` and `tooth_29` are grey (minor problem).
- The floss is a 1.8 mm rod, 300 mm long, resting on two rests on the tray.

## 1. Detect and count teeth
- [x] Camera-only detection (`wrist-cam` and/or `scene-cam`), without reading the config.
- [x] **Pass:** the count is exactly 16, and each detected center is within 5 mm of the true tooth center.
- [x] **Fail:** the count is not 16, any center is off by more than 5 mm, or a gum segment is counted as a tooth.
- [x] **Negative test:** move one tooth away with `set_prop_pose`. The count must then report 15.

## 2. Detect and document gaps between teeth
- [x] Measure all 15 neighbor gaps plus the midline gap (`tooth_24`/`tooth_25`).
- [x] **Pass:** every gap is found, each is within ±1 mm of its true value, and the smallest is reported as about 5.4 mm at 22/23. Output a table of tooth pair and gap in mm.
- [x] **Fail:** a gap is missing, a gap is off by more than 1 mm, or a gap is reported where two teeth touch.
- [x] **Negative test:** shift one tooth so it touches its neighbor. That pair must report a gap of 0 or "closed".

## 3. Check color and placement: cavity and minor cavity
- [x] Classify each tooth as healthy (white), minor (grey) or cavity (black), and name it by tooth number.
- [x] **Pass:** the result is exactly `{cavity: [24], minor: [20, 29]}` and the other 13 teeth are healthy.
- [x] **Fail:** any tooth is in the wrong class, or a tooth number is wrong.
- [x] **Negative test:** swap colors in the config, for example make `tooth_30` black. The result must follow the change.

## 4. Flossing tests (two arms)
Robot A is `left-arm` (+y) and robot B is `right-arm` (-y).
- [x] **4A. Pick up the floss.** A grips the +y end and B grips the -y end, then they lift it 50 mm.
  - **Pass:** `get_prop_pose floss` z rises by at least 45 mm, the rod stays level (tilt under 10°), and both grippers report that they're holding it.
  - **Fail:** the rod drops, slips out of either gripper, or tilts 10° or more.
- [x] **4B. Move along X with both arms at once.** Move the held floss +50 mm in x, then back.
  - **Pass:** the floss center moves 50 ± 5 mm in x, the y and z drift stay under 5 mm, the two arms' start times are within 0.2 s of each other, and the floss is never dropped.
  - **Fail:** a drop, drift of 5 mm or more, or one arm moving while the other waits.
- [x] **4C. Move along Y,** with the same pass and fail criteria applied to y.
- [x] **4D. Move along Z,** with the same criteria applied to z. Nothing may collide with the teeth or the table.

**Status 2026-12-11:** tests 1–4 pass on Den-Bot, 7/7 twice in a row (`code-1` `{"command":"run"}`).
Each test also runs alone: `{"command":"test","name":"count_teeth|gaps|colors|floss_pick|floss_x|floss_y|floss_z"}`.
How each test does it, plus the deviations, is in QC.md round 4:
- Detection uses the new `top-cam` (depth). Colour is sampled in `scene-cam`.
- The colour negative test swaps tooth positions instead of editing the config.
- The midline 24/25 gap is one of the 15 neighbour pairs.

## 5. Floss between teeth
- [ ] Details to come. A draft test: lower the held floss into the gap between `tooth_22` and `tooth_23` and back out. **Pass:** the floss reaches the gum line without moving any tooth (teeth are fixed, so check that the floss isn't stopped above the gap) and isn't dropped.

## Reset rule for every test
`reset` puts the floss and the tools back where they started (`sim-world` `{"command":"reset"}`) and sends both arms home. A test only counts if it passes twice in a row after a reset.

**What passes (15:50, Den-Bot):** `{"command":"run"}` → 7/7 (count_teeth, gaps, colors, floss_pick, floss_x, floss_y, floss_z), 55 s. Tasks: `crowns` pass, `gold` pass, `brush` pass (front teeth 24, 23 left arm → tray → 25, 26 right arm). `floss_gaps` does not pass yet (experimental). `{"command":"tasks"}` lists all of them with their start commands and last results.

**Experimental:** `floss_gaps` (task 9) is experimental: it is listed and runnable, but it is not counted as passing. Every task stops after at most 240 s (`TASK_TIMEOUT_S`) and reports `timed out` instead of hanging.

**Tasks 6–9 run on `code-1`** as background jobs: `{"command":"task","name":"brush|gold|crowns|floss_gaps"}`, then poll `{"command":"job"}`; `{"command":"stop"}` cancels. Each starts with a reset. Results and decisions: QC.md round 6.

## 6. Brush every tooth (one arm at a time)
- [ ] The left arm brushes teeth 17–24 (+y side) and the right arm 25–32. The brush is put down on the tray and picked up by the other arm to switch.
- [ ] For each tooth, the brush head sits at the tooth's outer face and strokes up and down at least twice.
- [ ] **Pass:** all 16 teeth are brushed. Each stroke spans at least 6 mm vertically. The head stays within 5 mm of the outer face. The brush's lowest point stays at least 1 mm above the gum top (z 0.78). The brush is never dropped. No tooth moves.
- [ ] **Fail:** a tooth is missed, the brush goes below the gum line, the brush is dropped, or a tooth moves.

## 7. Replace the black tooth with the gold tooth
- [ ] Remove `tooth_24` (black) from the jaw and put it on the tray. Place `gold_tooth` in its slot.
- [ ] **Pass:** the camera no longer finds a cavity. The tooth in slot 24 reads gold and is within 3 mm and 10° of the old tooth's pose. Every other tooth is unmoved (< 1 mm).
- [ ] **Fail:** the black tooth is still in the jaw, the gold tooth is off by more than 3 mm or 10°, or a neighbour moved.

## 8. Cap the grey teeth with the white crowns
- [ ] Put `crown_1` on tooth 20 and `crown_2` on tooth 29.
- [ ] **Pass:** each crown's centre is within 3 mm of its tooth's centre (x, y), and it rests on the tooth top (bottom within 3 mm). Yaw is within 10°. The camera then reads 20 and 29 as healthy (white).
- [ ] **Fail:** a crown misses, falls or tilts more than 10°, or the tooth still reads grey.

## 9. Floss between every pair of teeth
- [ ] For each of the 15 gaps, both arms hold the floss and lower it into the middle of the gap, then move it left and right (along the floss) at least twice by ±8 mm, then lift it out.
- [ ] **Gum line:** the gum top is at z = 0.780 m. The floss must stay at least 1 mm above it (centre ≥ 0.7819, because the floss is 1.8 mm thick).
- [ ] **Pass:** the floss passes through all 15 gaps; at each gap its axis is within 1.5 mm of the gap centre. It never goes below the gum line, is never dropped, and no tooth moves.
- [ ] **Fail:** a gap is missed, the floss goes into the gum, it is dropped, or a tooth moves.
