# Quality-control log

Every change made to Den-Bot or this repo is recorded here, newest first: what changed, why, and how it was checked.
Machine: Den-Bot (hackathons org, Sim Jam location), part `ca182f1f-0a02-4e93-a653-a4bbf16a86fc`.

## How to apply a change
1. Run `python scripts/gen_scene.py`, which writes `machine-configs/den-bot.json`.
2. Apply the config (Viam MCP `set_machine_config`, or paste it into the CONFIGURE tab's JSON view).
3. Restart the part: `viam machines part restart --part <id>`. The Isaac world builds props, arms and cameras only at startup, so a saved config alone does not change the scene. The restart takes about 3 minutes.
4. Check: `sim-world` `{"command":"status"}` shows the expected `world_state.transforms` count, and a `scene-cam` image looks right.

---

## 2026-12-11 · Head model with upper teeth (`head-model` branch, design only)
**Changed**
- Added `head_model/`: a 3D head around the existing lower jaw, built from the sketch `head_model/sketch_teeth_with_head.jpeg`. It includes OBJ/STL files, two renders (an isometric side view and a regular view) and the generator `head_model/build_head.py`.
- The new upper set (`upper_tooth_1..16`, `upper_gum_1..16`) mirrors the lower set about z=0.93 m, so the two rows are parallel. There is a 240 mm gap between the incisal tips. The mouth is open at the front and sides, and two 2F-85 grippers fit side by side with 46 mm clearance above and below.
- **Den-Bot's config and scene are not changed.** The existing jaw, tray, arms and dressing stay exactly as they are; the renders show a read-only copy of them for context.

**If we load it into Isaac later:** the cranium top is at z=1.46 m, so `top-cam` (at z=1.5 looking down) would see the head instead of the teeth. Isaac props are cubes only, so the teeth and gums port directly as cube props but the rounded skull would need to be approximated with boxes.
**Check:** `build_head.py` asserts that the gripper envelopes clear both tooth rows, and both renders were inspected visually.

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
