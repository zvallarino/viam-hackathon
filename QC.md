# Quality-control log

Every change made to Den-Bot or this repo is recorded here, newest first: what changed, why, and how it was checked.
Machine: Den-Bot (hackathons org, Sim Jam location), part `ca182f1f-0a02-4e93-a653-a4bbf16a86fc`.

## How to apply a change
1. Run `python scripts/gen_scene.py`, which writes `machine-configs/den-bot.json`.
2. Apply the config (Viam MCP `set_machine_config`, or paste it into the CONFIGURE tab's JSON view).
3. Restart the part: `viam machines part restart --part <id>`. The Isaac world builds props, arms and cameras only at startup, so a saved config alone does not change the scene. The restart takes about 3 minutes.
4. Check: `sim-world` `{"command":"status"}` shows the expected `world_state.transforms` count, and a `scene-cam` image looks right.

---

## 2026-12-11 · Round 8: env applied, final code, QC sweep (16:05)
- **Applied to Den-Bot:** the polished sim-world props (Round 7) + `floss_rest_mid_l/r` (0.64, ±0.10, top 0.773) + new `front-cam`. Part restarted (sandbox survived this time).
- **code-1** pinned to `b9113a9` (inline rev 38). **No task can run forever:** every background task is wrapped in `asyncio.wait_for(..., TASK_TIMEOUT_S=240)`; a timeout reports `passed:false, "timed out"`. `run` is synchronous and takes ~55 s.
- **Results after the env change (live, 16:07–16:14, new sandbox 38d45f3d):**

| Command | Result | Time |
|---|---|---|
| `run` (judge: 7 tests) | **PASS 7/7** (count 16, gaps worst 0.43 mm, colors cavity [24] minor [20,29], floss_pick 48.8 mm, floss_x/y/z ~50 mm) | 57 s |
| `task crowns` | **PASS** (0.4 / 0.3 mm, seated, 0° tilt) | 41 s |
| `task gold` | **PASS** (black tooth on tray, gold 0.05 mm from slot) | 39 s |
| `task brush` (teeth 23–26) | **PASS 4/4** (bottom ≥ 0.7816, strokes 8–10.5 mm, 1 re-grip) | 76 s |
| `task floss_gaps` | **EXPERIMENTAL – FAIL** (hand-off reached the mid rests, rod lost on the leg to the front teeth); ended cleanly | 25 s |

- **Last floss try (16:20, commit 9987954, code-1 only):** single-step leg 2 + drop recovery. Finding: the rod never left the mid rests — `floss_regrip_on` lets go and closes again at rod height, but the pads don't catch it (rod still at (0.64, 0, 0.774)). So the hand-off failure is the RE-GRIP, not the slide. Recovery then grabbed at the wrong height and pushed the rod onto the floor. floss_gaps stays EXPERIMENTAL; next step would be to grab ~1 mm lower on the rest (same as the first pick from the tray rests) and verify with the hold check before leaving.
- **Fix try (16:23, commit 229bd04):** re-grip uses the same grasp as the first pick (default tool orientation, rod pose measured). Drop recovery now works (rod picked up and put back on the rests at (0.6404, 0, 0.7739)). The re-grip on the mid rests still closes on air. **Likely cause:** the mid rests at x 0.64 are only 2 cm from the tray's back rim (x 0.662, top 0.770). The open fingers (±42 mm along x) land on the rim and tray, so the pads can't get down to the rod. **Fix for later:** move `floss_rest_mid_l/r` to x ≈ 0.60 (gen_scene.py FLOSS_MID_X and the code constant), then part restart. Not done today: a restart ends the sandbox for ~5 min during judging. floss_gaps stays EXPERIMENTAL.
- Registry module **0.0.9** built (linux/amd64 + darwin/arm64) from a clean `git archive` of b9113a9; Den-Bot pins 0.0.9; `simjam-test` answers `tasks` with floss_gaps marked experimental.

## 2026-12-11 · Round 7: office decor + ceiling light + front-cam (APPLIED 16:05 to Den-Bot, together with the two floss mid rests)
**Changed (config only, in `env_polish/den-bot.polished.json`)**
- 71 new fixed decor props (`world_state:false`): navy baseboards, turquoise wainscot and white chair rail on the back and side walls, a coral door, a framed window, a shelf with product boxes, an X-ray light box, a clock, a poster, a sink on the cabinet, two potted plants by the back wall, and a blue dentist chair on a rug facing the table.
- The floor-standing lamp is replaced by a ceiling-hung light. `lamp_pole` and `lamp_boom` are removed (the pole was ~0.75 m from the arm bases, inside UR5e reach). `lamp_head` is unchanged in the same spot, now hanging from a ceiling mount and drop rod.
- New camera `front-cam` at (1.05, 0, 0.95) aimed at the jaw (0.48, 0, 0.78), 1280x720, colour only. Nothing references it.
- **Unchanged:** the table and everything on it (teeth, gums, tray, tools), both arms and grippers, `top-cam`, `scene-cam`, `wrist-cam`, all services and modules (`dentist-bot` 0.0.7 as live at 15:53).

**Built on** the live config read at 15:53 (`env_polish/den-bot.before-polish.json`), after Zach paused. `env_polish/build_polish.py` re-checks everything (304 checks, see `env_polish/CHANGES.md`): only the two lamp props are removed, every other existing item is identical, no new prop touches the table or another object, and none blocks a camera's view of the jaw. `env_polish/diff.txt` lists one line per added/removed item.

**Known edge cases (not fixed, by choice):** with the gripper at full stretch (~1.0 m from the shoulder), the plant leaves (0.97–1.04 m) and the light panel (1.02 m) are at the edge of reach; the existing `cabinet` (0.85 m) is already within the left arm's reach. The new back and side walls show in `scene-cam`'s background, which `simjam-test` uses as its colour camera.

**To apply:** CONFIGURE tab → JSON view → paste `env_polish/den-bot.polished.json` → save → `viam machines part restart --part ca182f1f-0a02-4e93-a653-a4bbf16a86fc` (~3 min). If the live config changed since 15:53, re-run `python3 env_polish/build_polish.py` on a fresh `den-bot.before-polish.json` first. Reload any open Viam tab before the next save, or that save will drop the decor.
**Rollback:** paste `env_polish/den-bot.before-polish.json` back and restart.
**Check after applying:** `scene-cam` and `front-cam` images show the office; tasks still pass.
**Status:** not applied (no write access from this session); handed to Zach via this branch.

## 2026-12-11 · Round 6: dental tasks 6–9 on code-1 (`dental-tasks` branch)

**How code-1 is updated now (decision).** The Viam inline editor and the MCP read/update tools only handle files up to ~32 KB; the service is 40+ KB. code-1 is now `module/inline_loader.py`: it downloads `module/inline_generic_service.py` from GitHub at a pinned `COMMIT` and `exec`s it (cached in the temp dir). Update = commit + push, `python scripts/make_inline.py` first, then a one-line `COMMIT` edit to code-1 (MCP `edit_inline_module_code`). Needs the repo public (it is, since 14:40). Single source of truth stays `src/models/simjam_test.py`.

**New commands.** Tasks take minutes, longer than a DoCommand call should block (MCP times out ~60 s), so they run in the background:
`{"command":"task","name":"crowns|gold|brush|floss_gaps"}` starts one (after a reset); `{"command":"job"}` returns `running` and the result.

**General grip direction.** `arm_target(side, x, y, z, yaw)`: tool points down, jaws close along world angle `yaw` (tool y axis = closing axis, x = y × z). Jaws are symmetric, so of yaw / yaw+π the one nearer the current wrist is used (avoids 180° wrist flips and the IK's blind spot at exactly 180°). `move_both` interpolates yaw the short way (mod π). Offline check: every target of tasks 6–9 solves from home with the UR5e DH (`reach.py`, error < 1 mm).

**Vision for tasks.** `arch()` from top-cam: tooth centre, top z, arch tangent (from neighbour centres), outward normal (away from the arch centroid), outer-face distance (max of the top pixels along the normal). Tray items are fixed setup spots, read like the floss rod; graders use `get_prop_pose`.

| Task | Ability | Pass criteria (world truth) | Result |
|---|---|---|---|
| 8 crowns | left arm crown_1 → tooth 20, right arm crown_2 → tooth 29; jaws along the arch tangent; crown dropped from 2 mm | centre ≤ 5 mm, seat ≤ 4 mm, tilt ≤ 10° | **pass**: 0.4 / 0.3 mm, seat 0, tilt 0 (33 s) |
| 6 brush | left arm 24→17, brush back to tray, right arm 25→32. Brush long axis along the tooth normal, bristle end 0.5 mm off the outer face, 2 up/down strokes from gum+11 mm (brush bottom ≥ gum + 2 mm) to tooth top | tip within 4 mm of the face, stroke ≥ 6 mm, brush bottom never below gum top 0.780 | running |
| 7 gold | left arm grips tooth 24 radially (closing along its normal: neighbours are only 5.5 mm away), sets it on the tray at (0.805, 0.19); grips gold tooth across its depth and sets it in the slot | gold ≤ 4 mm from slot, seat ≤ 4 mm, tilt ≤ 10°; old tooth moved > 30 mm and on the tray | **pass** (after the fix below): gold 0.05 mm from slot, seat 0, tilt 0; black tooth on the tray (32 s) |
| 9 floss gaps | see below | per gap: rod within 1.5 mm of the gap centre line, below the shorter tooth top, lowest rod point over the gum ≥ 0.780 | not run yet |

**Fixes from the first runs.**
- Gold, run 1: the left arm went straight from home to over tooth 24; the IK picked a shoulder-back solution and the arm jammed (j1 −187° of −199°). Every one-arm task now stops over the tray first (`READY_PAD`), which keeps the IK on the good branch.
- Brush, run 1: 0/16. The brush slid ~5 mm down in the pads, so low strokes hit the gum (it reaches 6 mm past the tooth faces) and the left arm lost the brush at tooth 23; the right side ended 6 mm off the faces. Now strokes stay 6 mm above the gum, and each tooth's pose is corrected once from the measured brush pose (a stand-in for contact sensing). Run 2 reached tooth 31, then a runaway correction asked the IK for z 1.07; corrections are now capped at 10 mm (bigger means the brush is lost) and partial results are kept.
- Floss gaps, run 1: the rod fell out during the 45 cm carry from the tray to gap 17-18 (6 joint steps let the pad spacing drift). Now 14 steps, a hold check before each gap (abort if lost), and fewer moves per gap.

**Status at 15:35.**
- `run` (judges): **7/7 pass** in the new scene (tooth_24 loose), 55 s.
- Task `crowns`: **pass** (twice; 0.4 / 0.3 mm). Task `gold`: **pass** (0.05 mm). Started with `{"command":"task",...}`, polled with `job`; `{"command":"tasks"}` lists every test and task with its start command and the last result of each task (logged when it finishes).
- Task `brush`: **pass 4/4** (62.7 s, 1 re-grip; tips 0.5–1.6 mm off the faces, strokes 8–10 mm, bottom ≥ 0.7836). Cut to the front teeth (user, 15:30): left arm 24, 23 → brush back on the tray → right arm 25, 26. Teeth 24 and 23 already passed (tip 0.5–1.3 mm off the face, 8–9 mm strokes, bottom ≥ 0.782). Re-gripping the brush on the tray works once, not reliably twice.
- **Fix written, not deployed or tested (16:00, local only, per the user):** new fixed props `floss_rest_mid_l/r` at (0.64, ±0.10), top z 0.773 (same as the tray rests; outside the top-cam tooth area x < 0.62, clear of the brush and gripper paths). `task_floss_gaps` with `FLOSS_HANDOFFS = True` carries the level rod tray → mid rests (16.5 cm, 2 steps) → re-grip → front tooth tops 23–26 (10 cm) → re-grip → gap (≤ 13 cm, 1 step). The rim was rejected: it is 6 mm wide, so closing fingers would clamp the rim, not the rod. Needs a sim-world props update + part restart (which terminates the sandbox; `start_simulation` after). Other tests and tasks do not use these rests. Set `FLOSS_HANDOFFS = False` for the old carry.
- **Root cause found (15:55).** Carry split into straight 5 cm single-axis hops, exactly like the passing floss_x/y/z moves, with a hold check after each: the rod is lost at **hop 3 of 10** (after 15 cm of straight −x travel; the first 10 cm are fine, which is why floss_x passes). The 1.8 mm rod slides ~5 mm down the 22 mm finger pads at every start/stop (hold check measured 5–6 mm after one test), so after about three moves it is past the bottom of the pads and falls. Direction, turn and tilt are not the cause. Fix options for next time: (1) set the rod down on a rest near the jaw and re-grip every ~10 cm (like `regrip`), or a pair of rests next to the jaw so the carry is ≤ 10 cm; (2) grip the rod near the top of the pads (more sliding room; limited by the tray, ~4 mm); (3) a thicker floss rod or higher gripper force if the isaac-sim gripper exposes it.
- Task `floss_gaps`, last tries (15:45–15:50): carry split into checked phases. The rod is lost in the **level slide** (no turn, no tilt), so tilt is not the cause. Level rod (user's call) with the gap near the rod middle (outer pad 17 cm out, inner end inside the U, 19 mm short of the far teeth), two side gaps 21-22 and 20-21: still lost in the slide. The joint path is smooth (≤ 3.5° a step, offline). Not solved; marked experimental in `tasks`.
- Task `floss_gaps` (half mouth): **fails**: the rod is lost on the carry to the first gap in every run (5 runs), about 27 s in, whatever the step size. Cause not found in time; known issue.

**Decisions from the user (15:10).** Floss only half the mouth for time: gaps 17-18 … 24-25 (8 gaps), left arm holds the outer end, so the 180° turn-over is not used (code kept). The brush goes back on its tray spot after use (already the case).

**Floss gaps, runs 2–4: the rod is lost on the carry from the tray to the first gap** (it ends up lying on the front teeth). Tried: wrists turned gradually instead of snapping 20° (run 3), grippers pitched with the 14° rod tilt so the pads stay along it (run 4), 20 steps. Cause: the 2F-85 barely clamps a 1.8 mm rod, and between steps each arm follows its own joint-space curve, so the pad spacing drifts and the rod slides out. The floss tests (5 cm moves, 1 cm steps) hold it. Run 5: 1 cm steps on the carry.

**Floss geometry (task 9).** Gum top z = **0.780**. The rod goes into each gap at the middle of the shorter tooth (`(0.780 + top)/2`, ≈ 0.788–0.792) and never lower than 0.787 at the gap. It is tilted (rises 25 mm per 100 mm inward) because a level rod 300 mm long would hit the teeth across the arch; at the gap faces it is ± 3 mm, so its lowest point over the gum (± 18 mm) is ≥ 0.7826. Outer pad 50 mm outside the gap (gum ends ~18 mm out). Left-side gaps: left arm holds the outer end; before 25-26 the rod is lifted to z 0.87 and turned 180° about its middle, so each arm stays on its own side. Saw ± 8 mm along the rod twice per gap. The rod slides a few mm in the pads, so the rod-in-pad offset is measured once after pickup (world pose; documented shortcut) and added to the pad targets.

**Restart lesson (3rd time).** `viam machines part restart` on Den-Bot terminates the Isaac sandbox; recover with MCP `start_simulation` (~4 min). Batch scene changes so this happens once.

**Scene change.** `tooth_24` is now a loose prop (mass 0.03) standing on the gum (centre z 0.794) instead of fixed and sunk 3 mm, so the arm can take it out. Needs a part restart (props are built at startup).

## 2026-12-11 · Round 5: template module form (`hackathons:dentist-bot`)
**Changed**
- The repo now has the `viam-devrel/simjam-module-template` layout: `meta.json`, `build.sh`, `setup.sh`, `requirements.txt`, `src/main.py`, `src/models/simjam_test.py`, `scripts/rename.py` and `LICENSE` (Apache-2.0).
- `src/models/simjam_test.py` is `module/dentist.py` (the live inline code) ported to the template:
  - class `SimJamTest`, model `hackathons:dentist-bot:simjam-test`, with `reconfigure()`
  - `reset` / `run` / `status` per the template contract (`run` adds `run_time_s`)
  - Pillow and numpy come from `requirements.txt`, so the runtime `uv pip install` hack is gone in this form
- **`run` is shorter.** In `run`, X/Y/Z are chained on the grip from `floss_pick`; if the hold was lost, they reset and re-pick. Run on their own (`test`), they still reset and re-pick first. Reason: the old `run` took ~2 min, longer than a DoCommand call waits, and judges call `run` directly.
- `meta.json` visibility is **private** until submission. Switch it to `public` before `viam module update` at submit time.
- `gen_scene.py` also writes `machine-configs/isaac.json`: the submission config, with the registry module and the `simjam-test` service instead of the inline `code-1`.

**Verified locally** (Python 3.12, viam-sdk 0.86.1): importing via `main.py` registers the model; `validate_config` returns the 7 dependencies; `new`, `status` and unknown-command behave as the template expects; the PNG decoder matches Pillow bit for bit; the JPEG path works; IK reaches the floss grasp (0.0003 mm) and FK reproduces the home pose.

**Registered and built (approved by the user):**
- `hackathons:dentist-bot` is registered and **private**.
- 0.0.1 failed: `./setup.sh: Permission denied`, because files uploaded from Windows lose the exec bit. That version number is now used up.
  - Fix: `meta.json` runs `sh setup.sh` / `sh build.sh`; the exec bit is set in git; `.gitattributes` forces LF.
  - The first upload also included an untracked local `.claude/settings.local.json` (54 bytes of permissions, no secrets).
  - **Rule: build only from a clean `git archive HEAD` export** (`--path <export>`), never from the working folder.
- 0.0.2 built. Added to Den-Bot as service `simjam-test` beside the inline `code-1`. Den-Bot's module version is pinned (now 0.0.5) so it picks up each build.
- 0.0.2 `run`: **6/7**, 55 s. Chaining X/Y/Z on one grip let the rod slip; Y failed.
- 0.0.3: between the chained axis tests the rod is set back on its rests and re-gripped (`regrip`, ~5 s). Result **6/7**: X failed the hold check.
- 0.0.4: the hold check reports vertical and sideways separately. Result 7/7. It showed the real cause: the 1.8 mm rod **slides down the finger pads** 5–6 mm during the X/Y moves (sideways ≤ 0.7 mm). It stays pinched and is carried the full 50 mm.
- 0.0.5: the vertical hold limit went from 6 to 10 mm. That's about half the ~22 mm pad height, so the rod is still between the pads. A gripper that lets go drops its end by tens of mm, so the test can still fail. Sideways limit 15 mm.

**Verified on Den-Bot with the built module 0.0.5:** `run` passed **7/7 twice in a row**, in 53.4 s and 52.5 s (it starts with a reset). Max slide in the pads: 5.4 mm.

**Known weakness:** the rod slides in the pads (2F-85 on a 1.8 mm rod).
- To improve: grip force/friction, or one smooth move instead of 10 mm steps.

**Source of truth is now `src/models/simjam_test.py`.**
- `module/dentist.py` and the inline `code-1` service are the older inline copy: no regrip, the 6 mm 3-D hold check, and runtime Pillow.
- Remove both once the team agrees.

---

## TODO (owed)
- **Single source for scene values.** The jaw centre, scale, gum height, tooth sizes, expected conditions and camera poses are written twice: in `scripts/gen_scene.py` and as constants in `module/dentist.py` (`CAM_POS`, `GUM_TOP`, `TOOTH_DIMS`, `EXPECTED`, `SCENE_POS`/`SCENE_TGT`, the detection window, the numbering's y = 0 / +x assumption). Moving, rotating or rescaling the jaw needs a hand edit in both, and they can drift apart.
  - Plan (~15 min): `gen_scene.py` writes these values into the `simjam-test` / `code-1` service attributes; the module reads them in `new()`.
  - Until then, any jaw change means updating those constants by hand and rerunning `{"command":"run"}`.

---

## 2026-12-11 · Round 4: test abilities (TASKS.md tests 1–4)
**Decisions**
- **Where the code runs:** in an inline Python module on Den-Bot (service `code-1`). The source is mirrored in `module/dentist.py`. Creating an API key for a local client needed approval, and the inline module needs no key. It will move to the template module for release.
- **New sensor `top-cam`:** a depth camera looking straight down from (0.45, 0, 1.5), 1280×1280, fov 26° (≈0.5 mm per pixel at the teeth). Top-down means every tooth top is visible, with no occlusion.
- **Vision (tests 1–3) uses only the camera.** Depth is turned into world x, y and height. A pixel counts as a tooth when it is flat (low depth gradient, so side faces are dropped) and stands more than 6 mm above the gum top (0.78 m), inside the jaw area. 4-connected blobs of at least 8×8 mm are teeth.
- **Numbering:** blobs at +y are sorted front to back as 24→17; blobs at −y as 25→32.
- **Gap** = the smallest distance between the top-face pixels of neighbouring teeth.
- **Color:** mean brightness below 0.25 is a cavity, below 0.72 is minor, otherwise healthy.
- **Grading uses ground truth:** `get_prop_pose` plus the known tooth sizes. The abilities never read prop poses; only the grader does.
- **Negative checks run inside each test**, so each test can fail:
  - Count: move tooth_31 off the jaw; the count must read 15.
  - Gaps: slide tooth_21 against tooth_22; that gap must read closed.
  - Colors: swap tooth_24 with tooth_30; the cavity must follow to 30.
  - Each check then restores the moved props with `park_props`.
- **Floss (test 4):** both arms grasp the rod top-down at ±13 cm from its middle, with jaws closing across the rod. Moves use `move_to_position` in each arm's base frame, with the finger pads 140 mm below the flange. The two arms are launched together with `asyncio.gather`, and the start skew is measured.
  - Pass: lift ≥ 45 mm, tilt < 10°, and both grippers holding.
  - Axis moves: 50 ± 5 mm, drift < 5 mm, start skew ≤ 0.2 s; then the arms return.
  - The floss start position comes from the known tray setup (`get_prop_pose`), not from vision. Vision-guided grasping is a later improvement.
- **Commands on `code-1`:**
  - `{"command":"test","name":"count_teeth|gaps|colors|floss_pick|floss_x|floss_y|floss_z"}` runs one test.
  - `{"command":"run"}` runs all of them in order, with a reset before the floss group.
  - Also `reset`, `status`, `probe`, and `set` (tune constants live).
**Fixes found while making the tests pass**
- **Camera axes:** the top-cam image is mirrored in x relative to the first guess: world x = 0.45 + v·depth/f. Calibrated against `get_prop_pose`; centres now agree within 0.2 mm.
- **Gaps read ~0.5 mm high:** the flatness filter shaved the tooth edges. Each tooth top is now grown back over neighbouring pixels at the same height (±0.8 mm). Worst error 0.45 mm.
- **Closed-gap check:** pushing tooth_21 into tooth_22 merges the two tops, which shifts the numbering. The check is now "one pair fewer, or a gap ≤ 0.5 mm"; it reads 0.03 mm.
- **Results must be plain Python:** numpy values broke the protobuf response, so every result goes through `plain()`.
- **No Pillow in the inline venv** (and no pip). The module installs Pillow with `uv` on first use. PNG and raw RGBA decode without it.
- **Glare:** the straight-down camera sees the overhead light reflected off every flat tooth top; the black tooth read 0.95. Colour is now sampled in the angled `scene-cam`: each tooth's 3-D top centre, found by top-cam depth, is projected with scene-cam's pose and intrinsics, and a 3×3 median patch is taken.
- **Washed-out lighting:** grey 0.55 renders at ~0.90, so colour classes are relative to the median tooth (the healthy majority). A drop of more than 0.25 is a cavity; more than 0.025 is minor. Measured drops: cavity 0.45; minor 0.045–0.05; healthy ≤ 0.01.
- **The Isaac arm has no `move_to_position`** ("IK is Viam's job"). Added our own UR5e IK: standard DH, damped least squares from the current joints, steps capped at 0.2 rad, and the result wrapped the short way round. FK of the home joints reproduces `get_end_position` exactly. The arms then get `move_to_joint_positions`.
- **Moves while holding the rod** are split into 10 mm steps that both arms take together, so the rod isn't stretched or tilted.
- **Finger-pad depth `TCP_MM`:** 140 mm lifted the rod only 28 of 50 mm, so it was tuned to 155 mm.
- **The 2F-85 reports "not holding" on a 1.8 mm rod** (it closes almost fully). A gripper now counts as holding if it reports holding, or if the rod's axis passes within 6 mm of its pads. If one side lets go, the rod tips away and the check fails. Measured: 1.3–1.6 mm.
- **Each floss move test (X/Y/Z) resets and re-picks first.** A run once inherited a dropped rod, and a rod lying on the tray can't be re-grasped (the fingertips would hit the tray).
**Verified:** `{"command":"run"}` passed 7/7 twice in a row; each run starts with a reset. Each test also passed on its own.

| Test | Run 1 | Run 2 |
|---|---|---|
| count_teeth | 16 teeth, worst centre error 0.18 mm, 15 with one removed | same |
| gaps | 15 pairs, worst error 0.45 mm, smallest 22-23 = 5.54 mm (true 5.39), closed gap = 0.03 mm | same |
| colors | cavity [24], minor [20, 29], 13 healthy; after the swap, cavity → [30] | same |
| floss_pick (4A) | lift 48.8 mm, tilt 0.1°, rod 1.3 / 1.8 mm from the pads | 48.6 mm, 0.08° |
| floss_x (4B) | 49.95 mm, drift 0.9 mm, skew 0 s | 50.0 mm, drift 1.3 mm |
| floss_y (4C) | 49.55 mm, drift 0.4 mm | 50.7 mm, drift 0.9 mm |
| floss_z (4D) | 48.9 mm, drift 0.1 mm | 48.5 mm, drift 0.2 mm |

Live module source: inline module v17, mirrored line for line in `module/dentist.py`.

- **`run` takes ~2 min:** longer than an MCP/CLI call waits. The run continues on the machine; read the result with `{"command":"status"}`.
- `scripts/gen_scene.py` now writes `top-cam`, the inline module entry and `code-1`, so regenerating keeps them.
- **Incident:** the part restart for `top-cam` left the sandbox `terminated` again (the same as in round 3). Recovered with `start_simulation`. Rule: after every restart, check `read_simulation`.

---

## 2026-12-11 · Round 3: gaps, floss and tool sizes
**Changed**
- Tooth gap raised from 1 mm to 2 mm (real size), with an extra check that clears the front-teeth midline. The smallest gap is now 5.4 mm (`tooth_22`/`tooth_23`).
- **Floss:** a movable rod, 1.8 mm square (1/3 of the smallest gap) and 300 mm long, sitting on two rests so both grippers can wrap it. It replaces the fixed capsule spool. Isaac's movable props can only be boxes.
- **Floss pick:** one blade, 1.8 mm thick (floss thickness), 30 × 70 mm, on a stand. Isaac can't join two boxes, so the handle is the same thickness, which you allowed.
- **Gold tooth** is now the same size as `tooth_24` (15 × 18 × 27 mm).
- **Crowns** are the `tooth_20` size plus 1.5 mm per side (24 × 27 × 26 mm), so they fit over the tooth.
- The tray is wider (200 mm) to make room for two rows.
- Added `TASKS.md`, the pass/fail checklist.

**Gripper check:** the logs have no gripper errors (only normal startup waits), and both grippers report `ready`.
**Incident:** the restart left the cloud GPU sandbox terminated (offline for more than 6 minutes). I restarted it with Viam MCP `start_simulation`. If Den-Bot stays offline, check `read_simulation`.
**Check:** `status` shows 44 transforms (32 jaw + 3 tray + 3 rests/stand + 6 tools), matching the count. The scene camera shows the floss on its rests, the pick on its stand, the crowns and the gold tooth.
**Status:** verified. The arms still start pointed away from the jaw (carried over from round 2).

## 2026-12-11 · Round 2: dentist office with two arms (`jaw-scene` branch)
**Changed**
- Two **UR5e** arms (`left-arm` at y=+0.42, `right-arm` at y=-0.42), each with a **Robotiq 2F-85** gripper, mounted on a table top at z=0.75 m.
- The jaw, unchanged at 3x size, sits centered between the arms at (0.45, 0).
- A tool tray at x=0.76 holds `crown_1`, `crown_2`, `gold_tooth`, `brush` and `floss_pick`. These are movable cube props.
- `floss-spool` is a fixed capsule (`viam-labs:isaac-sim:obstacle`). Isaac props can only be cubes, and a movable cylinder or a rope was ruled out to keep the physics light.
- Office dressing (all fixed, with `world_state:false` to keep the world-state sync cheap): tile floor, mint walls, base cabinet, overhead exam lamp, table legs.
- The table obstacle moved up to the new table height.
- Removed the starter's vision and grasp services and their modules (`shape-finder`, `detections-to-segments`, `obstacles-pointcloud`, `grasp-pose`). They were unused and had been logging errors.
- `pick-arm` is renamed `right-arm`. `wrist-cam` now rides on the right arm.

**Why we chose the UR5e:** it is the most widely deployed cobot, it is a supported Isaac asset, and it already worked on Den-Bot. The 2F-85 is the most common cobot gripper.

**Check:** `status` should show about 40 transforms (32 jaw props, 3 tray pieces and 5 tools; the dressing is excluded). Confirm on the scene camera that both arms, the jaw and the tray are visible.
**Status:** verified. `status` shows 40 transforms. The scene camera shows the office, both UR5e arms, the jaw and the tray with all 6 tools. Known issue: the arms start with their base joints pointed up and outward instead of toward the jaw. Flip the `initial_joint_positions_deg` base angles next round.

## 2026-12-11 · Round 1: lower jaw
- Replaced the vision-pick starter's blocks and bins with a 3x-scale lower jaw: 16 pink gum segments and 16 teeth.
- Teeth: 13 white (healthy), 2 grey (`tooth_20` and `tooth_29`, minor problem), 1 black (`tooth_24`, cavity).
- **Check:** `status` reported 32 transforms, and the scene camera showed the jaw.
- **Lesson:** a config save does not rebuild Isaac props. You must restart the part.
- The original starter config is kept in `machine-configs/den-bot.backup.json`.
