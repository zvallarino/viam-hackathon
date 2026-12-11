# Handoff: dentist robot (Sim Jam, Dec 11)

**Deadline: 4:30 PM.** Judges run the entry from the README, and the machine must stay online until 5:50 PM.
**Repo:** github.com/zvallarino/viam-hackathon, branch `jaw-scene`. Change log: `QC.md`.
**Machine:** Den-Bot (hackathons org, Sim Jam location). Isaac Sim runs in Viam's cloud.

## What exists now
- An office scene: a table with two UR5e arms and 2F-85 grippers (`left-arm`, `right-arm`), the lower jaw between them, and a tool tray holding 2 crowns, a gold tooth, a brush, a floss pick and a floss spool.
- `scripts/gen_scene.py` regenerates the whole machine config. `scripts/gen_jaw.py` builds the jaw on its own.
- Teeth: 13 white, 2 grey (`tooth_20`, `tooth_29`), 1 black (`tooth_24`, cavity).

## Open tasks (pick one, then write your name next to it)
1. **Module from the template** (needed to submit)
   - Fork github.com/viam-devrel/simjam-module-template into this repo's layout.
   - Run `python3 scripts/rename.py den-bot-dentist`.
   - Run `viam module create --name den-bot-dentist --public-namespace hackathons`, then `viam module update`.
2. **Task logic in `run_task`** (`src/models/simjam_test.py`). Suggested test: an arm visits each tooth and reads its color from `wrist-cam`. The run **passes** if it flags `tooth_24` as a cavity and `tooth_20` and `tooth_29` as minor, and **fails** otherwise. `reset` calls `sim-world` `{"command":"reset"}`.
3. **Motion obstacles:** props are invisible to the motion planner. Add a box obstacle per tooth row, or around the jaw and the tray.
4. **Release:**
   - `viam module build start --version 0.0.1 --from-source --wait`
   - Add the module and a `simjam-test` generic service to Den-Bot.
   - Test `reset`, then `run`.
5. **README:** run steps a stranger can follow. This is worth 35 of the 100 points.
6. **Submit:**
   - Make the repo **public** and add an Apache-2.0 LICENSE.
   - Open an issue at github.com/viamrobotics/sim-jam/issues/new?template=submission.yml with the team name, repo, machine link, simulator (Isaac, cloud), the pasted config and a 2-3 sentence description.
   - **No API keys.**

## Rules that save time
- After changing the config, **restart the part** (`viam machines part restart --part ca182f1f-0a02-4e93-a653-a4bbf16a86fc`, about 3 minutes). Isaac doesn't rebuild props, arms or cameras otherwise.
- Don't edit the config during someone's run, because saving resets the cell.
- Log every change in `QC.md`.
