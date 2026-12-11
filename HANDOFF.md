# Handoff: dentist robot (Sim Jam, Dec 11)

**Deadline: 4:30 PM.** Judges run the entry from the README, and the machine must stay online until 5:50 PM.
**Repo:** github.com/zvallarino/viam-hackathon, branch `jaw-scene`.
- `QC.md`: log of every change, with how it was checked
- `TASKS.md`: the ability checklist, with pass/fail tests
**Machine:** Den-Bot (hackathons org, Sim Jam location), part `ca182f1f-0a02-4e93-a653-a4bbf16a86fc`. Isaac Sim runs in Viam's cloud.

## What exists now (verified at round 3)
- **Room:** a dentist office with a table at 0.75 m, two **UR5e** arms with **Robotiq 2F-85** grippers (`left-arm` = robot A at +y, `right-arm` = robot B at -y), `wrist-cam` on the right arm, and `scene-cam`.
- **Jaw** between the arms: 16 teeth, `tooth_17` through `tooth_32`, at 3x scale.
  - 13 white, 2 grey (`tooth_20` and `tooth_29`, minor problem), 1 black (`tooth_24`, cavity).
  - Every gap is at least 5.4 mm; the smallest is at `tooth_22`/`tooth_23`.
- **Tray**:
  - `floss`: a 1.8 mm rod, 300 mm long, on two rests
  - `floss_pick`: a 1.8 mm blade on a stand
  - `crown_1` and `crown_2`: grey-tooth size plus 1.5 mm per side
  - `gold_tooth`: the same size as `tooth_24`
  - `brush`
- **Scripts:** `scripts/gen_scene.py` regenerates the whole machine config (`machine-configs/den-bot.json`). `scripts/gen_jaw.py` builds the jaw and the preview.
- **Known issue:** both arms start with their bases turned away from the jaw. The fix is to flip the base angles in `initial_joint_positions_deg` in `gen_scene.py`.

## Two AIs work on this repo: coordination rules (read first)
- **Den-Bot is one shared simulator.** Only one agent may move arms or props at a time. A test run by one agent while the other is moving things will fail or break the other's run. Before driving the robot, say so to the user; when you are done, `{"command":"reset"}`.
- **Who edits what:**
  - Claude session A (team lead) owns the **inline module `code-1`** (dental tasks 6–9, TASKS.md) and branch `dental-tasks`.
  - Don't edit `code-1`'s code without asking: two edits to an inline module overwrite each other.
  - The registry module (`src/models/simjam_test.py`, service `simjam-test`, release 0.0.N) is free for the other agent. Say which version you publish in QC.md.
- **Git:** work on your own branch, pull before you push, and never force-push `jaw-scene`. Log every decision in QC.md (newest first) with your agent name.
- **Config changes** (`set_machine_config`, part restart) change the scene for both. Agree with the user first. After a restart, check `read_simulation` and run `start_simulation` if it says terminated.

## Round 6: dental tasks 6–9 on code-1 (branch `dental-tasks`, see QC.md round 6)
- **code-1 is now a loader** (`module/inline_loader.py`): it runs `module/inline_generic_service.py` from GitHub at a pinned `COMMIT` (the inline editor caps files at ~32 KB). To update: edit `src/models/simjam_test.py`, run `python scripts/make_inline.py`, commit and push, then change `COMMIT` in code-1. The module reloads within a minute, which kills any running job.
- Run a task: `{"command":"task","name":"crowns|gold|brush|floss_gaps"}`, then poll `{"command":"job"}` (shows `progress`, then `result`).
- List everything: `{"command":"tasks"}`. Status (15:35): `run` 7/7, crowns pass, gold pass (live scene has tooth_24 loose), brush = front teeth 24, 23, 25, 26, floss_gaps fails (rod lost on the carry). Details: QC.md round 6.
- Registry module `hackathons:dentist-bot`: 0.0.6 built from `dental-tasks` (tasks included); 0.0.7 = brush on the front teeth; **Den-Bot pins 0.0.7** (service `simjam-test`, same commands as code-1). 0.0.8 = floss_gaps marked experimental. **0.0.9 (16:02) = final: env applied, floss hand-off rests, 240 s task timeout; Den-Bot pins 0.0.9.** code-1 pins commit b9113a9 (inline rev 38). Next free version: 0.0.10.

## Round 5: module form works (hackathons:dentist-bot 0.0.5, private)
- Service `simjam-test` on Den-Bot runs the registry module: `{"command":"run"}` returns 7/7 in ~53 s (twice in a row).
- Source: `src/models/simjam_test.py`.
- Release: commit, `git archive HEAD` into an empty folder, then `viam module build start --module <folder>/meta.json --path <folder> --version 0.0.N --from-source --wait`. Next free version: see above.
- Den-Bot pins the module version: bump it in CONFIGURE after a build.
- At submit: set `meta.json` visibility to public, run `viam module update`, make the repo public, write the README (template TODOs).

## Round 4: tests 1–4 pass (7/7, twice in a row)
- The tests live in service `code-1` (an inline Python module on Den-Bot). The source is mirrored in `module/dentist.py`; edit it with the MCP tools `read_inline_module_code` / `edit_inline_module_code`. Saving reloads the module in about 1 minute.
- Run one test: `viam` DoCommand on `code-1` `{"command":"test","name":"count_teeth"}`. Names: `count_teeth`, `gaps`, `colors`, `floss_pick`, `floss_x`, `floss_y`, `floss_z`.
- Run all: `{"command":"run"}` takes ~2 min, longer than the call waits. Read the result with `{"command":"status"}`. `{"command":"reset"}` resets the cell.
- New camera `top-cam` (straight-down depth). Colours are sampled in `scene-cam`: don't move it, or update `SCENE_POS`/`SCENE_TGT` in the module.
- Decisions and gotchas: QC.md round 4.

## Open tasks (pick one, then write your name next to it)
1. **Module from the template** (critical path, needed to submit)
   - Fork github.com/viam-devrel/simjam-module-template into this repo's layout.
   - Run `python3 scripts/rename.py den-bot-dentist`.
   - Run `viam module create --name den-bot-dentist --public-namespace hackathons`, then `viam module update`.
2. **Abilities:** build them in the order of `TASKS.md`. Tick each box only after its test passes twice in a row after a reset.
   1. Count teeth
   2. Measure gaps
   3. Cavity and minor colors
   4. Flossing with two arms: 4A pick up, then moves along 4B X, 4C Y and 4D Z
   5. Floss between teeth (details to come)
3. **The `run` DoCommand** (`src/models/simjam_test.py`): its pass/fail should come from the `TASKS.md` tests. `reset` calls `sim-world` `{"command":"reset"}` and sends both arms home.
4. **Motion obstacles:** props are invisible to the motion planner. Add box obstacles around the jaw and the tray (at least 5 mm thick).
5. **Release:**
   - `viam module build start --version 0.0.1 --from-source --wait`
   - Add the module and a `simjam-test` generic service to Den-Bot.
   - Test `reset`, then `run`.
6. **README:** run steps a stranger can follow. This is worth 35 of the 100 points.
7. **Submit:**
   - Make the repo **public** and add an Apache-2.0 LICENSE.
   - Open an issue at github.com/viamrobotics/sim-jam/issues/new?template=submission.yml with the team name, repo, machine link, simulator (Isaac, cloud), the pasted config and a 2-3 sentence description.
   - **No API keys.**

## Rules that save time
- **Change the scene through the script:** edit `gen_scene.py` or `gen_jaw.py`, run `python scripts/gen_scene.py`, then apply `machine-configs/den-bot.json`. Don't hand-edit the JSON in the app, because the next generate will overwrite it.
- After changing the config, **restart the part** (`viam machines part restart --part ca182f1f-0a02-4e93-a653-a4bbf16a86fc`, about 3–4 minutes). Isaac doesn't rebuild props, arms or cameras otherwise.
- **If Den-Bot stays offline for more than 5 minutes,** the cloud GPU sandbox has probably stopped.
  - Check it with Viam MCP `read_simulation`.
  - Start it with `start_simulation` or **Start simulation** in the app.
  - It also stops after 60 minutes with no movement, so restart it before judging.
- Don't edit the config during someone's run, because saving resets the cell.
- Isaac props are boxes only. Use `viam-labs:isaac-sim:obstacle` for fixed spheres and capsules.
- Log every change in `QC.md`, then commit and push.
