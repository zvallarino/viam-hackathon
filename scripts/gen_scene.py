"""Build the full dentist-office scene for Den-Bot (Isaac Sim) and write machine-configs/den-bot.json.

Layout (meters, world frame; table top at z = 0.75):
  - Two UR5e arms with Robotiq 2F-85 grippers, mounted on the table facing each other:
    left-arm at y = +0.42, right-arm at y = -0.42.
  - The lower jaw (from gen_jaw.py) centered between them.
  - A steel tool tray in front of the jaw: 2 crowns, 1 gold tooth, 1 brush, 1 floss pick
    (movable cube props) and a floss spool (fixed capsule obstacle; Isaac props are cubes only).
  - Dentist-office dressing: tile floor, mint walls, base cabinet, overhead exam lamp.

Usage:  python scripts/gen_scene.py [--scale 3]
Applying it needs a part restart: the Isaac world builds props, arms and cameras only at startup.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import gen_jaw

ROOT = Path(__file__).resolve().parent.parent
TABLE_TOP = 0.75
JAW_CENTER = (0.45, 0.0)
ARM_X, ARM_Y = 0.45, 0.42
TRAY_X = 0.76
FLOSS_MID_X = 0.64   # hand-off floss rests on the table, outside the top-cam tooth area (x < 0.62)


def box(name, pos, size, color, fixed=True, mass=None, world_state=None):
    p = {"name": name, "type": "cube", "size": 1, "fixed": fixed, "color": color,
         "position": [round(v, 4) for v in pos], "scale": [round(v, 4) for v in size]}
    if mass is not None:
        p["mass"] = mass
    if world_state is not None:
        p["world_state"] = world_state
    return p


def decor():
    """Fixed, purely visual props (kept out of world-state sync to save time per tick)."""
    w = dict(world_state=False)
    steel, white, mint = [0.62, 0.64, 0.67], [0.93, 0.94, 0.95], [0.72, 0.88, 0.85]
    props = [
        box("floor_tile", (0.3, 0.0, -0.004), (4.0, 4.0, 0.008), [0.86, 0.86, 0.83], **w),
        box("wall_back", (-0.9, 0.0, 1.3), (0.05, 4.0, 2.6), mint, **w),
        box("wall_side", (0.3, 2.0, 1.3), (4.0, 0.05, 2.6), mint, **w),
        box("table", (0.5, 0.0, TABLE_TOP - 0.02), (0.9, 1.3, 0.04), white, world_state=False),
        box("cabinet", (-0.55, 1.4, 0.43), (0.6, 0.9, 0.86), white, **w),
        box("cabinet_top", (-0.55, 1.4, 0.875), (0.64, 0.94, 0.03), [0.35, 0.55, 0.6], **w),
        # overhead exam lamp: pole, boom, head
        box("lamp_pole", (-0.2, 0.0, 1.0), (0.04, 0.04, 2.0), steel, **w),
        box("lamp_boom", (0.12, 0.0, 1.98), (0.66, 0.035, 0.035), steel, **w),
        box("lamp_head", (0.45, 0.0, 1.9), (0.22, 0.14, 0.07), [0.98, 0.96, 0.85], **w),
    ]
    for i, (x, y) in enumerate([(0.08, 0.62), (0.92, 0.62), (0.08, -0.62), (0.92, -0.62)]):
        props.append(box(f"table_leg_{i}", (x, y, (TABLE_TOP - 0.04) / 2), (0.05, 0.05, TABLE_TOP - 0.04), steel, **w))
    return props


def tray_and_tools(floss_t, teeth):
    """Tool tray. floss_t = floss thickness (1/3 of the smallest tooth gap).

    Isaac props are single boxes, so:
      - floss: a thin square rod (floss_t x floss_t), raised on two rests so both
        grippers can wrap it (left arm takes the +y end, right arm the -y end).
      - floss pick: one thin blade, floss_t thick, so the part that goes between
        teeth fits the gap; it rests on a stand so a gripper can reach under it.
      - gold tooth = cavity tooth (tooth_24) size; crowns = minor tooth (tooth_20)
        size plus 1.5 mm per side so they fit over it.
    """
    z0 = TABLE_TOP
    steel, rim = [0.78, 0.8, 0.83], [0.7, 0.72, 0.75]
    cav = next(t["scale"] for t in teeth if t["name"] == "tooth_24")
    minor = next(t["scale"] for t in teeth if t["name"] == "tooth_20")
    crown = [minor[0] + 0.003, minor[1] + 0.003, minor[2] + 0.002]
    top = z0 + 0.008
    rest_h = 0.015
    porcelain, gold = [1.0, 1.0, 0.97], [0.85, 0.65, 0.13]
    xa, xb = TRAY_X - 0.045, TRAY_X + 0.045  # back row (small tools), front row (floss)
    return [
        box("tray", (TRAY_X, 0.0, z0 + 0.004), (0.2, 0.44, 0.008), steel),
        box("tray_rim_front", (TRAY_X + 0.098, 0.0, z0 + 0.012), (0.006, 0.44, 0.016), rim),
        box("tray_rim_back", (TRAY_X - 0.098, 0.0, z0 + 0.012), (0.006, 0.44, 0.016), rim),
        box("floss_rest_l", (xb, 0.09, top + rest_h / 2), (0.02, 0.02, rest_h), rim),
        box("floss_rest_r", (xb, -0.09, top + rest_h / 2), (0.02, 0.02, rest_h), rim),
        # hand-off rests for task 9 (floss every gap): the rod slides down the pads ~5 mm per move, so it is set
        # down and re-gripped here on the way to the jaw (QC.md round 6). Same top height as the tray rests.
        box("floss_rest_mid_l", (FLOSS_MID_X, 0.10, (top + rest_h + z0) / 2), (0.02, 0.02, top + rest_h - z0), rim),
        box("floss_rest_mid_r", (FLOSS_MID_X, -0.10, (top + rest_h + z0) / 2), (0.02, 0.02, top + rest_h - z0), rim),
        box("pick_stand", (xa, -0.15, top + rest_h / 2), (0.012, 0.03, rest_h), rim),
        box("crown_1", (xa, 0.17, top + crown[2] / 2), crown, porcelain, fixed=False, mass=0.02),
        box("crown_2", (xa, 0.12, top + crown[2] / 2), crown, porcelain, fixed=False, mass=0.02),
        box("gold_tooth", (xa, 0.07, top + cav[2] / 2), cav, gold, fixed=False, mass=0.03),
        box("brush", (xa, -0.04, top + 0.009), (0.02, 0.15, 0.018), [0.1, 0.6, 0.72], fixed=False, mass=0.03),
        box("floss_pick", (xa, -0.15, top + rest_h + floss_t / 2), (0.03, 0.07, floss_t),
            [0.45, 0.85, 0.6], fixed=False, mass=0.005),
        box("floss", (xb, 0.0, top + rest_h + floss_t / 2), (floss_t, 0.30, floss_t),
            [0.97, 0.97, 1.0], fixed=False, mass=0.005),
    ]


def components(jaw_and_props):
    arm_common = {"asset": "ur5e", "max_joint_deg_s": 30, "max_joint_deg_s2": 60, "world": "sim-world"}
    mm = lambda v: round(v * 1000, 1)
    comps = [
        {"name": "sim-world", "api": "rdk:component:generic", "model": "viam-labs:isaac-sim:world",
         "attributes": {"headless": True, "livestream": False, "world_state_store": "world-state",
                        "props": jaw_and_props}},
        {"name": "table", "api": "rdk:component:generic", "model": "rdk:builtin:obstacle",
         "frame": {"parent": "world", "translation": {"x": 500, "y": 0, "z": mm(TABLE_TOP - 0.02)}},
         "attributes": {"geometries": [{"label": "table", "type": "box", "x": 900, "y": 1300, "z": 40,
                                        "translation": {"x": 0, "y": 0, "z": 0}}]}},
    ]
    for side, y, base_deg in (("left", ARM_Y, -90), ("right", -ARM_Y, 90)):
        comps.append({"name": f"{side}-arm", "api": "rdk:component:arm", "model": "viam-labs:isaac-sim:arm",
                      "frame": {"parent": "world", "translation": {"x": mm(ARM_X), "y": mm(y), "z": mm(TABLE_TOP)}},
                      "attributes": {**arm_common,
                                     "initial_joint_positions_deg": [base_deg, -90, 90, -90, -90, 0]}})
        comps.append({"name": f"{side}-gripper", "api": "rdk:component:gripper", "model": "viam-labs:isaac-sim:gripper",
                      "frame": {"parent": f"{side}-arm", "translation": {"x": 0, "y": 0, "z": 134}},
                      "attributes": {"arm": f"{side}-arm", "asset": "robotiq_2f_85", "world": "sim-world"}})
    comps += [
        {"name": "wrist-cam", "api": "rdk:component:camera", "model": "viam-labs:isaac-sim:camera",
         "frame": {"parent": "right-arm", "translation": {"x": 0, "y": 150, "z": 30}},
         "attributes": {"world": "sim-world", "depth": True, "width": 640, "height": 480,
                        "parent_prim": "/World/right_arm/wrist_3_link"}},
        {"name": "scene-cam", "api": "rdk:component:camera", "model": "viam-labs:isaac-sim:camera",
         "frame": {"parent": "world", "translation": {"x": 1500, "y": -900, "z": 1500}},
         "attributes": {"world": "sim-world", "width": 1280, "height": 720,
                        "target": [JAW_CENTER[0] + 0.1, 0.0, TABLE_TOP + 0.05]}},
        # top-down depth camera for the tooth tests (QC round 4)
        {"name": "top-cam", "api": "rdk:component:camera", "model": "viam-labs:isaac-sim:camera",
         "attributes": {"world": "sim-world", "depth": True, "width": 1280, "height": 1280, "fov_deg": 26,
                        "position": [JAW_CENTER[0], 0, 1.5], "target": [JAW_CENTER[0] - 0.0001, 0, 0.79]}},
    ]
    return comps


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scale", type=float, default=3.0)
    args = ap.parse_args()

    gen_jaw.TABLE_TOP_M = TABLE_TOP
    gum, teeth, footprints = gen_jaw.build(args.scale, JAW_CENTER, 0.0)
    gen_jaw.check(teeth, footprints)
    gap = gen_jaw.min_gap(footprints)[0]
    floss_t = round(gap / 3, 4)
    print(f"smallest tooth gap {gap * 1000:.1f} mm -> floss {floss_t * 1000:.1f} mm thick")
    props = decor() + gum + teeth + tray_and_tools(floss_t, teeth)
    # Task 7 (gold swap): the black tooth must come out, so it is a loose prop standing on the gum (not sunk in it)
    for t in teeth:
        if t["name"] == "tooth_24":
            t["fixed"] = False
            t["mass"] = 0.03
            t["position"][2] = round(TABLE_TOP + gen_jaw.GUM_HEIGHT_MM * args.scale / 1000 + t["scale"][2] / 2 + 0.0005, 5)

    cfg = {
        "components": components(props),
        "modules": [{"type": "registry", "name": "isaac-sim", "module_id": "viam-labs:isaac-sim",
                     "version": "0.0.7-rc6", "first_run_timeout": "2h0m0s"},
                    # test abilities (module/dentist.py), inline module on Den-Bot
                    {"type": "registry", "name": "hackathons_37368773-fbd4-4bb9-b684-a4197be32ede",
                     "module_id": "hackathons:37368773-fbd4-4bb9-b684-a4197be32ede", "version": "latest"}],
        "services": [{"name": "world-state", "api": "rdk:service:world_state_store",
                      "model": "rdk:builtin:builtin", "attributes": {}},
                     {"name": "code-1", "api": "rdk:service:generic",
                      "model": "hackathons:37368773-fbd4-4bb9-b684-a4197be32ede:generic-service",
                      "attributes": {"world": "sim-world", "camera": "top-cam"}}],
    }
    out = ROOT / "machine-configs" / "den-bot.json"
    out.write_text(json.dumps(cfg, indent=2) + "\n", encoding="utf-8")
    # submission form: the registry module hackathons:dentist-bot instead of the inline module (same code)
    sub = json.loads(json.dumps(cfg))
    sub["modules"] = [sub["modules"][0], {"type": "registry", "name": "hackathons_dentist-bot",
                                          "module_id": "hackathons:dentist-bot", "version": "latest"}]
    sub["services"] = [sub["services"][0], {"name": "simjam-test", "api": "rdk:service:generic",
                                            "model": "hackathons:dentist-bot:simjam-test",
                                            "attributes": {"world": "sim-world", "camera": "top-cam",
                                                           "color_camera": "scene-cam"}}]
    (ROOT / "machine-configs" / "isaac.json").write_text(json.dumps(sub, indent=2) + "\n", encoding="utf-8")
    names = [p["name"] for p in props]
    print(f"{len(props)} props ({sum(n.startswith('tooth_') for n in names)} teeth, "
          f"{sum(not p['fixed'] for p in props)} movable tools); "
          f"{len(cfg['components'])} components -> {out.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
