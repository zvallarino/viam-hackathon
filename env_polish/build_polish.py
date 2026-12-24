"""Build a polished Den-Bot config LOCALLY for review. Never talks to Viam.

Input : den-bot.before-polish.json   read-only backup of the live config
Output: den-bot.polished.json        backup + new background props + front-cam
        diff.txt, CHANGES.md, preview_*.png

Additive except the old floor lamp (lamp_pole, lamp_boom): every other existing component, prop, service and module stays
byte-identical (the table and everything on it included). Each new prop is
checked: fixed + untracked, off the table, inside the room, >= REACH_CLEAR from
both arm bases, no overlap with any existing or new prop, and not blocking any
camera's view of the jaw.
"""
import copy
import difflib
import json
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
BACKUP = os.path.join(HERE, "den-bot.before-polish.json")
REACH_CLEAR = 0.95   # m; UR5e reach is ~0.85 m from the base
ARM_BASES = {"left-arm": (0.45, 0.42, 0.75), "right-arm": (0.45, -0.42, 0.75)}
TABLE_ZONE = ((0.5, 0.0, 0.40), (0.50, 0.70, 0.40))   # table + legs + 5 cm, floor to 0.8 m
ROOM = dict(x0=-0.875, x1=2.3, y0=-2.0, y1=1.975, z0=0.0)
JAW = (0.45, 0.0, 0.79)
# existing decor replaced by a ceiling-hung light (the pole was ~0.75 m from the arm bases: within reach)
REMOVE = {"lamp_pole", "lamp_boom"}
CEILING_Z = 2.6   # top of the existing walls
CAMERAS = {"top-cam": (0.45, 0, 1.5), "scene-cam": (1.5, -0.9, 1.5), "front-cam": (1.05, 0, 0.95)}

# palette: vibrant but clean
TURQ, CORAL, SUN, NAVY = (0.05, 0.66, 0.74), (0.98, 0.42, 0.38), (1.0, 0.80, 0.22), (0.16, 0.22, 0.38)
WHITE, STEEL, BLUE = (0.96, 0.97, 0.98), (0.62, 0.64, 0.67), (0.12, 0.45, 0.88)
LEAF, LEAF2, POT, POT2 = (0.22, 0.68, 0.32), (0.35, 0.80, 0.38), (0.86, 0.46, 0.26), (0.96, 0.72, 0.28)
SKY, GLASS_FRAME = (0.62, 0.84, 0.98), (0.95, 0.95, 0.95)


def yaw_q(deg):
    a = np.radians(deg) / 2
    return np.array([np.cos(a), 0, 0, np.sin(a)])


def pitch_q(deg):
    a = np.radians(deg) / 2
    return np.array([np.cos(a), 0, np.sin(a), 0])


def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def quat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def prop(name, pos, scale, color, q=None):
    p = {"color": [round(c, 3) for c in color], "fixed": True, "name": name,
         "position": [round(float(v), 4) for v in pos], "scale": [round(float(v), 4) for v in scale],
         "size": 1, "type": "cube", "world_state": False}
    if q is not None:
        p["orientation_wxyz"] = [round(float(v), 6) for v in q]
    return p


def build_new_props():
    P = []
    add = lambda *a, **k: P.append(prop(*a, **k))  # noqa: E731
    # --- back wall (x = -0.875 face), door gap y in [-1.8, -1.0] ---
    for seg, (y0, y1) in enumerate(((-2.0, -1.8), (-1.0, 0.92), (1.88, 1.95))):  # gaps: door, cabinet
        cy, ly = (y0 + y1) / 2, y1 - y0
        add(f"back_baseboard_{seg}", (-0.8625, cy, 0.05), (0.025, ly, 0.10), NAVY)
        add(f"back_wainscot_{seg}", (-0.8675, cy, 0.50), (0.015, ly, 0.80), TURQ)
        add(f"back_chair_rail_{seg}", (-0.8625, cy, 0.92), (0.025, ly, 0.04), WHITE)
    add("door_panel", (-0.870, -1.40, 1.00), (0.010, 0.68, 2.00), CORAL)
    add("door_jamb_l", (-0.8625, -1.77, 1.03), (0.025, 0.06, 2.06), WHITE)
    add("door_jamb_r", (-0.8625, -1.03, 1.03), (0.025, 0.06, 2.06), WHITE)
    add("door_header", (-0.8625, -1.40, 2.03), (0.025, 0.68, 0.06), WHITE)
    add("door_handle", (-0.855, -1.12, 1.00), (0.02, 0.10, 0.03), STEEL)
    add("xray_frame", (-0.855, 0.60, 1.50), (0.03, 0.60, 0.45), (0.30, 0.32, 0.36))
    add("xray_panel", (-0.835, 0.60, 1.50), (0.01, 0.52, 0.37), (0.85, 0.93, 1.00))
    add("wall_clock", (-0.855, -0.60, 1.85), (0.03, 0.30, 0.30), WHITE)
    add("wall_clock_rim", (-0.837, -0.60, 1.85), (0.006, 0.26, 0.26), CORAL)
    add("shelf", (-0.80, -0.20, 1.19), (0.15, 0.60, 0.02), WHITE)
    for i, (dy, h, col) in enumerate(((-0.43, 0.14, CORAL), (-0.30, 0.10, SUN), (-0.18, 0.16, TURQ),
                                      (-0.05, 0.08, BLUE), (0.06, 0.12, LEAF2))):
        add(f"shelf_item_{i}", (-0.80, dy, 1.20 + h / 2), (0.08, 0.07, h), col)
    add("sink_basin", (-0.55, 1.25, 0.93), (0.30, 0.35, 0.08), WHITE)
    add("sink_faucet", (-0.76, 1.25, 1.00), (0.04, 0.04, 0.14), STEEL)
    # --- side wall (y = 1.975 face) ---
    add("side_baseboard", (0.7125, 1.9625, 0.05), (3.175, 0.025, 0.10), NAVY)
    add("side_wainscot", (0.7125, 1.9675, 0.50), (3.175, 0.015, 0.80), TURQ)
    add("side_chair_rail", (0.7125, 1.9625, 0.92), (3.175, 0.025, 0.04), WHITE)
    add("poster", (0.30, 1.96, 1.40), (0.50, 0.02, 0.70), SUN)
    add("poster_smile", (0.30, 1.948, 1.30), (0.26, 0.004, 0.05), CORAL)
    add("poster_tooth", (0.30, 1.948, 1.52), (0.16, 0.004, 0.20), WHITE)
    wx0, wx1, wz0, wz1, t = 1.0, 1.8, 1.05, 1.85, 0.05
    add("window_glass", ((wx0 + wx1) / 2, 1.968, (wz0 + wz1) / 2), (wx1 - wx0 - 2 * t, 0.006, wz1 - wz0 - 2 * t), SKY)
    add("window_frame_top", ((wx0 + wx1) / 2, 1.9625, wz1 - t / 2), (wx1 - wx0, 0.025, t), GLASS_FRAME)
    add("window_frame_bottom", ((wx0 + wx1) / 2, 1.9625, wz0 + t / 2), (wx1 - wx0, 0.025, t), GLASS_FRAME)
    add("window_frame_left", (wx0 + t / 2, 1.9625, (wz0 + wz1) / 2), (t, 0.025, wz1 - wz0 - 2 * t - 0.002), GLASS_FRAME)
    add("window_frame_right", (wx1 - t / 2, 1.9625, (wz0 + wz1) / 2), (t, 0.025, wz1 - wz0 - 2 * t - 0.002), GLASS_FRAME)
    add("window_mullion_v", ((wx0 + wx1) / 2, 1.957, (wz0 + wz1) / 2), (0.03, 0.012, wz1 - wz0 - 2 * t - 0.002), GLASS_FRAME)
    half_open = (wx1 - wx0) / 2 - t
    seg_len = half_open - 0.015 - 0.002
    for nm, sgn in (("window_mullion_h", -1), ("window_mullion_h2", 1)):
        add(nm, ((wx0 + wx1) / 2 + sgn * (0.015 + half_open) / 2, 1.957, (wz0 + wz1) / 2), (seg_len, 0.012, 0.03), GLASS_FRAME)
    add("window_sill", ((wx0 + wx1) / 2, 1.93, wz0 - 0.015), (wx1 - wx0 + 0.1, 0.09, 0.03), WHITE)
    # --- plants along the back wall ---
    for name, (px, py), hgt, col, ls in (("plant_tall", (-0.64, -0.80), 1.25, POT, 1.0),
                                         ("plant_short", (-0.67, 0.15), 0.95, POT2, 0.85)):
        add(f"{name}_pot", (px, py, 0.16), (0.24, 0.24, 0.32), col)
        add(f"{name}_pot_rim", (px, py, 0.335), (0.27, 0.27, 0.03), NAVY)
        add(f"{name}_soil", (px, py, 0.355), (0.21, 0.21, 0.01), (0.35, 0.22, 0.12))
        add(f"{name}_stem", (px, py, (0.36 + hgt * 0.6) / 2), (0.03, 0.03, hgt * 0.6 - 0.36), (0.30, 0.45, 0.20))
        for k, (dz, sz, yaw, c) in enumerate(((0.55, 0.30, 0, LEAF), (0.72, 0.26, 45, LEAF2), (0.88, 0.20, 20, LEAF))):
            z = hgt * dz + (0.0 if k else 0.02)
            add(f"{name}_leaves_{k}", (px, py, z), (sz * ls, sz * ls, sz * ls * 0.8), c, q=yaw_q(yaw))
    # --- ceiling-hung exam light: existing lamp_head stays exactly where it is ---
    head_top = 1.9 + 0.07 / 2
    add("ceiling_light_mount", (0.45, 0.0, CEILING_Z - 0.01), (0.30, 0.30, 0.02), WHITE)
    add("ceiling_light_rod", (0.45, 0.0, (head_top + CEILING_Z - 0.02) / 2), (0.035, 0.035, CEILING_Z - 0.02 - head_top), STEEL)
    add("ceiling_light_collar", (0.45, 0.0, head_top + 0.015), (0.08, 0.08, 0.03), STEEL)
    add("ceiling_light_panel", (0.45, 0.0, 1.9 - 0.035 - 0.003), (0.18, 0.10, 0.006), (1.0, 0.98, 0.80))
    # --- dentist chair, facing the table, out of arm reach ---
    C = np.array([1.75, -1.45])
    f = np.array([0.5, 0.0]) - C
    f /= np.linalg.norm(f)
    yaw = np.degrees(np.arctan2(f[1], f[0]))
    side = np.array([-f[1], f[0]])
    qy = yaw_q(yaw)

    def at(fx, sy, z):
        xy = C + f * fx + side * sy
        return (xy[0], xy[1], z)

    add("chair_rug", at(0.12, 0, 0.002), (0.95, 0.75, 0.004), SUN, q=qy)
    add("chair_rug_border", at(0.12, 0, 0.0045), (0.80, 0.60, 0.001), CORAL, q=qy)
    add("chair_base_plate", at(0.0, 0, 0.03), (0.50, 0.40, 0.05), WHITE, q=qy)
    add("chair_pedestal", at(0.0, 0, 0.27), (0.20, 0.20, 0.44), STEEL, q=qy)
    add("chair_seat", at(0.0, 0, 0.53), (0.55, 0.50, 0.10), BLUE, q=qy)
    add("chair_backrest", at(-0.32, 0, 0.82), (0.10, 0.48, 0.55), BLUE, q=qmul(qy, pitch_q(-18)))
    add("chair_headrest", at(-0.42, 0, 1.15), (0.08, 0.28, 0.14), BLUE, q=qmul(qy, pitch_q(-18)))
    add("chair_footrest", at(0.44, 0, 0.40), (0.38, 0.42, 0.07), BLUE, q=qmul(qy, pitch_q(20)))
    for s in (1, -1):
        add(f"chair_armrest_{'l' if s > 0 else 'r'}", at(-0.02, s * 0.29, 0.68), (0.40, 0.07, 0.05), WHITE, q=qy)
        add(f"chair_arm_post_{'l' if s > 0 else 'r'}", at(-0.12, s * 0.29, 0.62), (0.05, 0.05, 0.08), STEEL, q=qy)
    return P, yaw


FRONT_CAM = {"api": "rdk:component:camera",
             "attributes": {"fov_deg": 50, "height": 720, "position": [1.05, 0, 0.95],
                            "target": [0.48, 0, 0.78], "width": 1280, "world": "sim-world"},
             "model": "viam-labs:isaac-sim:camera", "name": "front-cam"}


# ---------------------------------------------------------------------------
# geometry checks (oriented boxes)
# ---------------------------------------------------------------------------
def obb(p):
    c = np.array(p["position"], float)
    h = np.array(p["scale"], float) * p.get("size", 1) / 2
    R = quat(p["orientation_wxyz"]) if "orientation_wxyz" in p else np.eye(3)
    return c, R, h


def corners(p):
    c, R, h = obb(p)
    return np.array([c + R @ (h * s) for s in np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])])


def overlap(a, b, tol=0.001):
    """Separating-axis test; True if the boxes interpenetrate by more than tol."""
    ca, Ra, ha = a
    cb, Rb, hb = b
    axes = [Ra[:, i] for i in range(3)] + [Rb[:, i] for i in range(3)]
    axes += [np.cross(Ra[:, i], Rb[:, j]) for i in range(3) for j in range(3)]
    d = cb - ca
    for ax in axes:
        n = np.linalg.norm(ax)
        if n < 1e-9:
            continue
        ax = ax / n
        ra = np.sum(ha * np.abs(Ra.T @ ax))
        rb = np.sum(hb * np.abs(Rb.T @ ax))
        if abs(d @ ax) > ra + rb - tol:
            return False
    return True


def dist_point(pt, box):
    c, R, h = box
    local = R.T @ (np.array(pt) - c)
    return float(np.linalg.norm(np.maximum(0, np.abs(local) - h)))


def inside(pt, box):
    c, R, h = box
    return bool(np.all(np.abs(R.T @ (np.array(pt) - c)) <= h))


def build():
    before = json.load(open(BACKUP))
    new, yaw = build_new_props()
    after = copy.deepcopy(before)
    world = next(c for c in after["components"] if c["name"] == "sim-world")
    kept = [q for q in world["attributes"]["props"] if q["name"] not in REMOVE]
    world["attributes"]["props"] = kept + copy.deepcopy(new)
    after["components"].append(copy.deepcopy(FRONT_CAM))
    return before, after, new, yaw


def group(name):
    """Pieces of one object (e.g. all chair_* parts) may touch each other."""
    parts = name.split("_")
    if name == "lamp_head" or name.startswith("ceiling_light"):
        return "light"
    return "_".join(parts[:2]) if parts[0] in ("plant", "back") else parts[0]


def check(before, after, new):
    res = []
    b_comp = {c["name"]: c for c in before["components"]}
    a_comp = {c["name"]: c for c in after["components"]}
    for name, comp in b_comp.items():
        if name != "sim-world":
            res.append((f"component `{name}` unchanged", a_comp.get(name) == comp, ""))
    res.append(("only new component is `front-cam`", set(a_comp) - set(b_comp) == {"front-cam"}, ""))
    bw, aw = b_comp["sim-world"], a_comp["sim-world"]
    res.append(("sim-world settings (other than the prop list) unchanged",
                {k: v for k, v in aw["attributes"].items() if k != "props"} ==
                {k: v for k, v in bw["attributes"].items() if k != "props"} and
                {k: v for k, v in aw.items() if k != "attributes"} == {k: v for k, v in bw.items() if k != "attributes"}, ""))
    bp, ap = bw["attributes"]["props"], aw["attributes"]["props"]
    kept = [q for q in bp if q["name"] not in REMOVE]
    gone = {q["name"] for q in bp} - {q["name"] for q in ap}
    res.append((f"only {sorted(REMOVE)} removed (old floor-standing lamp)", gone == REMOVE, ""))
    res.append((f"all other {len(kept)} existing props (table, teeth, gums, tray, tools, decor, lamp_head) identical, same order",
                ap[:len(kept)] == kept, ""))
    res.append(("removed props were not on the table",
                all(q["position"][2] - q["scale"][2] / 2 > 0.8 or not overlap(obb(q), (np.array(TABLE_ZONE[0]), np.eye(3), np.array(TABLE_ZONE[1])))
                    for q in bp if q["name"] in REMOVE), ""))
    res.append(("services unchanged (`code-1`, `simjam-test`, `world-state`)", after.get("services") == before.get("services"), ""))
    res.append(("modules unchanged", after.get("modules") == before.get("modules"), ""))
    res.append(("nothing else changed", {k: v for k, v in after.items() if k != "components"} ==
                {k: v for k, v in before.items() if k != "components"}, ""))
    names = [p["name"] for p in bp]
    res.append(("new prop names are unique and new", len({p["name"] for p in new}) == len(new) and
                not ({p["name"] for p in new} & set(names)), ""))
    table = (np.array(TABLE_ZONE[0]), np.eye(3), np.array(TABLE_ZONE[1]))
    old_boxes = [(q["name"], obb(q)) for q in bp if q["name"] not in REMOVE | {"floor_tile"}]
    new_boxes = [(p["name"], obb(p)) for p in new]
    worst = min(dist_point(b, bx) for _, bx in new_boxes for b in ARM_BASES.values())
    for p, (_, bx) in zip(new, new_boxes):
        n = p["name"]
        res.append((f"`{n}` fixed and untracked", p["fixed"] and not p["world_state"], ""))
        res.append((f"`{n}` off the table", not overlap(bx, table), ""))
        cs = corners(p)
        ok = (cs[:, 0].min() >= ROOM["x0"] - 1e-6 and cs[:, 0].max() <= ROOM["x1"] and
              cs[:, 1].min() >= ROOM["y0"] and cs[:, 1].max() <= ROOM["y1"] + 1e-6 and cs[:, 2].min() >= ROOM["z0"] - 1e-6)
        res.append((f"`{n}` inside the room", ok, ""))
        d = min(dist_point(b, bx) for b in ARM_BASES.values())
        res.append((f"`{n}` out of arm reach", d >= REACH_CLEAR, f"{d:.2f} m"))
        for on, ob in old_boxes:
            if overlap(bx, ob) and group(on) != group(n):
                res.append((f"`{n}` clear of existing `{on}`", False, "overlaps"))
        for nn, nb in new_boxes:
            if nn < n and group(n) != group(nn) and overlap(bx, nb):
                res.append((f"`{n}` clear of new `{nn}`", False, "overlaps"))
    for cam, pos in CAMERAS.items():
        blocked = [n for n, bx in new_boxes
                   if any(inside(np.array(pos) + t * (np.array(JAW) - np.array(pos)), bx) for t in np.linspace(0, 1, 400))]
        res.append((f"no new prop blocks `{cam}`'s view of the jaw", not blocked, ", ".join(blocked)))
    bad = [r for r in res if not r[1]]
    if bad:
        raise SystemExit("SAFETY CHECK FAILED:\n" + "\n".join(f"- {c} {d}" for c, _, d in bad))
    return res, worst


# ---------------------------------------------------------------------------
# preview renderer (cubes)
# ---------------------------------------------------------------------------
CUBE_F = [[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1],
          [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]]


def look(eye, tgt):
    eye = np.array(eye, float)
    f = np.array(tgt, float) - eye
    f /= np.linalg.norm(f)
    r = np.cross(f, [0, 0, 1])
    if np.linalg.norm(r) < 1e-6:
        r = np.array([1.0, 0, 0])
    r /= np.linalg.norm(r)
    return eye, r, np.cross(r, f), f


def render(props, cam, W=1280, H=720, fov=50, ortho=None, highlight=()):
    eye, r, u, f = cam
    ss = 2
    w, h = W * ss, H * ss
    focal = (h / 2) / np.tan(np.radians(fov) / 2)
    zb = np.full((h, w), np.inf)
    img = np.full((h, w, 3), 0.16)
    pid = np.full((h, w), -1)
    L1 = np.array([0.4, -0.5, 0.8]) / np.linalg.norm([0.4, -0.5, 0.8])
    L2 = np.array([-0.5, 0.6, 0.4]) / np.linalg.norm([-0.5, 0.6, 0.4])

    def proj(V):
        rel = np.atleast_2d(V) - eye
        cx, cy, cz = rel @ r, rel @ u, rel @ f
        if ortho:
            return w / 2 + cx * ortho * ss, h / 2 - cy * ortho * ss, cz
        return w / 2 + focal * cx / cz, h / 2 - focal * cy / cz, cz

    for k, p in enumerate(props):
        V = corners(p)
        sx, sy, cz = proj(V)
        if not ortho and np.any(cz <= 0.02):
            continue
        col = np.array(p["color"])
        for a, b, c in CUBE_F:
            n = np.cross(V[b] - V[a], V[c] - V[a])
            n /= np.linalg.norm(n) + 1e-12
            if n @ f > 0:
                n = -n
            shade = 0.42 + 0.48 * max(0.0, n @ L1) + 0.2 * max(0.0, n @ L2)
            xs, ys = (sx[a], sx[b], sx[c]), (sy[a], sy[b], sy[c])
            x0, x1 = max(0, int(min(xs))), min(w - 1, int(max(xs)) + 1)
            y0, y1 = max(0, int(min(ys))), min(h - 1, int(max(ys)) + 1)
            if x1 < x0 or y1 < y0:
                continue
            d = (ys[1] - ys[2]) * (xs[0] - xs[2]) + (xs[2] - xs[1]) * (ys[0] - ys[2])
            if abs(d) < 1e-9:
                continue
            X, Y = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
            w0 = ((ys[1] - ys[2]) * (X - xs[2]) + (xs[2] - xs[1]) * (Y - ys[2])) / d
            w1 = ((ys[2] - ys[0]) * (X - xs[2]) + (xs[0] - xs[2]) * (Y - ys[2])) / d
            m = (w0 >= 0) & (w1 >= 0) & (w0 + w1 <= 1)
            z = w0 * cz[a] + w1 * cz[b] + (1 - w0 - w1) * cz[c]
            zz = zb[y0:y1 + 1, x0:x1 + 1]
            m &= z < zz
            zz[m] = z[m]
            img[y0:y1 + 1, x0:x1 + 1][m] = np.clip(col * shade, 0, 1)
            pid[y0:y1 + 1, x0:x1 + 1][m] = k
    edge = np.zeros(pid.shape, bool)
    edge[:-1] |= pid[:-1] != pid[1:]
    edge[:, :-1] |= pid[:, :-1] != pid[:, 1:]
    img[edge] *= 0.45
    if highlight:
        hl = np.isin(pid, [i for i, p in enumerate(props) if p["name"] in highlight])
        pad = np.pad(hl, 3, constant_values=True)
        inner = pad[:-6, 3:-3] & pad[6:, 3:-3] & pad[3:-3, :-6] & pad[3:-3, 6:]
        img[hl & ~inner] = [1.0, 0.45, 0.1]   # outline drawn inside new items only
    im = Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8)).resize((W, H), Image.LANCZOS)
    return im, lambda V: tuple(v / ss for v in proj(V)[:2])


def font(sz):
    for p in ("/System/Library/Fonts/Helvetica.ttc", "/Library/Fonts/Arial.ttf"):
        if os.path.exists(p):
            return ImageFont.truetype(p, sz)
    return ImageFont.load_default()


def label(im, title, sub):
    d = ImageDraw.Draw(im, "RGBA")
    d.rounded_rectangle([12, 10, 1040, 82], 8, fill=(0, 0, 0, 150))
    d.text((24, 16), title, fill=(255, 255, 255), font=font(28))
    d.text((24, 52), sub, fill=(225, 225, 225), font=font(17))
    return im


def previews(props, new_names):
    out = lambda n: os.path.join(HERE, n)  # noqa: E731
    im, _ = render(props, look((2.75, -3.0, 2.2), (0.25, 0.2, 0.8)), W=1600, H=1000, fov=52)
    label(im, "Polished office - overview", "Table and everything on it unchanged. Floor lamp replaced by a ceiling-hung light. Arms not drawn.")
    im.save(out("preview_room.png"))
    im, _ = render(props, look((2.9, 1.0, 1.9), (-0.2, -0.6, 0.7)), W=1600, H=1000, fov=55)
    label(im, "Polished office - second angle (door, plants, chair)", "Chair faces the table. Arms not drawn.")
    im.save(out("preview_room_2.png"))
    im, _ = render(props, look((1.5, -0.9, 1.5), (0.55, 0, 0.8)), fov=55, highlight=new_names)
    label(im, "Approx. scene-cam view (used by simjam-test as its colour camera)",
          "New items outlined in orange. FOV is a guess: scene-cam has no fov set. Arms not drawn.")
    im.save(out("preview_scenecam.png"))
    im, _ = render(props, look((1.05, 0, 0.95), (0.48, 0, 0.78)), fov=50, highlight=new_names)
    label(im, "New front-cam view", "(1.05, 0, 0.95) -> (0.48, 0, 0.78), 50 deg FOV. Arms not drawn.")
    im.save(out("preview_frontcam.png"))
    im, proj = render(props, look((0.2, -0.0001, 7.0), (0.2, 0, 0)), W=1100, H=1100, ortho=250)
    d = ImageDraw.Draw(im, "RGBA")
    for name, b in ARM_BASES.items():
        cx, cy = proj(np.array(b))
        for rad, wd in ((0.85, 1), (REACH_CLEAR, 3)):
            R = rad * 250
            d.ellipse([cx[0] - R, cy[0] - R, cx[0] + R, cy[0] + R], outline=(255, 80, 80), width=wd)
        d.ellipse([cx[0] - 7, cy[0] - 7, cx[0] + 7, cy[0] + 7], fill=(255, 80, 80))
    label(im, "Top-down plan", "Red: arm reach 0.85 m (thin) and 0.95 m safety line (thick). Everything new is outside.")
    im.save(out("preview_plan.png"))


def canonical(cfg):
    """One line per prop / component / service / module, sorted by name, so the diff
    shows exactly which items were added or removed (a plain JSON diff mis-aligns lists)."""
    lines = []
    for c in sorted(cfg["components"], key=lambda c: c["name"]):
        if c["name"] == "sim-world":
            rest = {k: v for k, v in c.items() if k != "attributes"}
            rest["attributes"] = {k: v for k, v in c["attributes"].items() if k != "props"}
            lines.append("component sim-world " + json.dumps(rest, sort_keys=True))
            lines += ["  prop " + json.dumps(p, sort_keys=True)
                      for p in sorted(c["attributes"]["props"], key=lambda p: p["name"])]
        else:
            lines.append(f"component {c['name']} " + json.dumps(c, sort_keys=True))
    lines += [f"service {x['name']} " + json.dumps(x, sort_keys=True) for x in cfg.get("services", [])]
    lines += [f"module {x.get('name')} " + json.dumps(x, sort_keys=True) for x in cfg.get("modules", [])]
    return lines


def main():
    for stale in ("den-bot.polished_a.json", "den-bot.polished_b.json", "diff_a.txt", "diff_b.txt") + tuple(
            f"preview_{t}_{v}.png" for t in "ab" for v in ("plan", "room", "scenecam", "frontcam")):
        if os.path.exists(os.path.join(HERE, stale)):
            os.remove(os.path.join(HERE, stale))
    before, after, new, yaw = build()
    res, worst = check(before, after, new)
    json.dump(after, open(os.path.join(HERE, "den-bot.polished.json"), "w"), indent=2)
    a, b = canonical(before), canonical(after)
    diff = list(difflib.unified_diff(a, b, "live (backup)", "polished", lineterm="", n=0))
    open(os.path.join(HERE, "diff.txt"), "w").write("\n".join(diff) + "\n")
    removed = [l for l in diff if l.startswith("-") and not l.startswith("---")]
    added = [l for l in diff if l.startswith("+") and not l.startswith("+++")]
    assert len(removed) == len(REMOVE) and all(any(f'"name": "{n}"' in l for n in REMOVE) for l in removed), removed
    props = next(c for c in after["components"] if c["name"] == "sim-world")["attributes"]["props"]
    previews(props, [p["name"] for p in new])
    groups = {}
    for p in new:
        g = p["name"].split("_")[0]
        groups.setdefault(g, []).append(p["name"])
    L = ["# Den-Bot environment polish - local review", "",
         "Built locally from `den-bot.before-polish.json` (read-only backup). **Nothing has been sent to Viam.**", "",
         "## What changes", "",
         f"- **{len(new)} new fixed background props** (all `world_state: false`) and one new camera `front-cam`.",
         "- **Removed (old floor-standing lamp):** `lamp_pole` and `lamp_boom`. The pole was ~0.75 m from the arm bases,",
         "  inside UR5e reach. `lamp_head` stays exactly where it was, now hung from the ceiling.",
         "- **Nothing else existing is modified**: table, teeth, gums, tray, tools, walls, cabinet, lamp_head, arms, grippers,"
         "  `top-cam`, `scene-cam`, `wrist-cam`, services and modules are byte-identical.",
         f"- Diff (`diff.txt`, one line per item): {len(removed)} removed ({', '.join(sorted(REMOVE))}), {len(added)} added.",
         "- Parts of one object (chair, each plant, window, door, ...) may touch each other; nothing may touch an",
         "  existing prop or a different new object.",
         f"- Dentist chair faces the table (yaw {yaw:.0f} deg) on a rug; closest new prop to an arm base: {worst:.2f} m "
         f"(UR5e reach ~0.85 m).", "",
         "| group | props |", "|---|---|"]
    L += [f"| {g} | {', '.join(f'`{n}`' for n in ns)} |" for g, ns in groups.items()]
    L += ["", "## Things to know before applying", "",
          "- The back and side walls appear in `scene-cam`'s background, and `simjam-test` uses `scene-cam` as its",
          "  colour camera: confirm with the teammate that their test only looks at the teeth.",
          "- Saving the config resets the sim (every prop, including movable `tooth_24`, returns to its start pose)",
          "  and needs a part restart (~3 min). Apply only at a time the flossing teammate picks.",
          "- Rollback: paste `den-bot.before-polish.json` back into the CONFIGURE tab, save, restart.", "",
          f"## Safety check: {sum(ok for _, ok, _ in res)}/{len(res)} passed", ""]
    L += [f"- [x] {c}" + (f" ({d})" if d else "") for c, ok, d in res]
    L += ["", "Previews: `preview_room.png`, `preview_room_2.png`, `preview_plan.png`, `preview_scenecam.png`, "
              "`preview_frontcam.png`", ""]
    open(os.path.join(HERE, "CHANGES.md"), "w").write("\n".join(L))
    print(f"{len(new)} new props; {sum(ok for _, ok, _ in res)}/{len(res)} checks passed; "
          f"{len(removed)} removed diff lines; closest to arm base {worst:.2f} m")


if __name__ == "__main__":
    main()
