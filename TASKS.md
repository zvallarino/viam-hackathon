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
