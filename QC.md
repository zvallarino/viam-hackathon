# Quality-control log

Every change made to Den-Bot or this repo is recorded here, newest first: what changed, why, and how it was checked.
Machine: Den-Bot (hackathons org, Sim Jam location), part `ca182f1f-0a02-4e93-a653-a4bbf16a86fc`.

## How to apply a change
1. Run `python scripts/gen_scene.py`, which writes `machine-configs/den-bot.json`.
2. Apply the config (Viam MCP `set_machine_config`, or paste it into the CONFIGURE tab's JSON view).
3. Restart the part: `viam machines part restart --part <id>`. The Isaac world builds props, arms and cameras only at startup, so a saved config alone does not change the scene. The restart takes about 3 minutes.
4. Check: `sim-world` `{"command":"status"}` shows the expected `world_state.transforms` count, and a `scene-cam` image looks right.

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
