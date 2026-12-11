"""Generate a simplified lower jaw (pink gum + 16 colored teeth) as Isaac Sim world props.

Every piece is a fixed, rotated cube prop for `viam-labs:isaac-sim:world`
(`sim-world.attributes.props`). Teeth use Universal numbering for the lower
jaw: tooth_17 (patient's left third molar) ... tooth_24 / tooth_25 (central
incisors) ... tooth_32 (right third molar). The patient faces +x, so their
left side is +y.

Usage (from the repo root):
    python scripts/gen_jaw.py                 # 3x real size, centered at (0.5, 0)
    python scripts/gen_jaw.py --scale 5       # bigger jaw
    python scripts/gen_jaw.py --center 0.45 0.1 --yaw-deg 15

Writes:
    scenes/lower_jaw.props.json      the jaw props only
    scenes/lower_jaw_preview.svg     top-down preview
    machine-configs/den-bot.json     Den-Bot config with the jaw swapped in
                                     (built from machine-configs/den-bot.backup.json)
"""

from __future__ import annotations

import argparse
import copy
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

# ---- Colors (RGB 0..1) ------------------------------------------------------
GUM_PINK = [0.93, 0.55, 0.60]
HEALTHY = [0.95, 0.95, 0.92]  # white
MINOR = [0.55, 0.55, 0.55]  # grey: minor problem
CAVITY = [0.05, 0.05, 0.05]  # black: cavity

# Which teeth are not healthy (fixed placement: one in front, two mid-side).
CONDITION = {
    24: ("cavity", CAVITY),  # lower left central incisor (front)
    20: ("minor", MINOR),  # lower left second premolar (middle of left side)
    29: ("minor", MINOR),  # lower right second premolar (middle of right side)
}

# ---- Real-size tooth dimensions, midline outward (mm) -----------------------
# (type, width along arch, depth cheek-to-tongue, crown height above gum)
TOOTH_TYPES = [
    ("central_incisor", 5.0, 6.0, 9.0),
    ("lateral_incisor", 5.5, 6.5, 9.5),
    ("canine", 7.0, 7.5, 11.0),
    ("first_premolar", 7.0, 7.5, 8.5),
    ("second_premolar", 7.0, 8.0, 8.0),
    ("first_molar", 11.0, 10.5, 7.5),
    ("second_molar", 10.5, 10.0, 7.0),
    ("third_molar", 10.0, 9.5, 6.5),
]
LEFT_NUMBERS = [24, 23, 22, 21, 20, 19, 18, 17]  # patient's left, midline outward
RIGHT_NUMBERS = [25, 26, 27, 28, 29, 30, 31, 32]  # patient's right, midline outward

GAP_MM = 2.0  # min space between neighboring teeth (real mm); room for a crown plus floss
GUM_HEIGHT_MM = 10.0  # how far the gum rises off the table
GUM_EXTRA_DEPTH_MM = 4.0  # gum is wider (cheek-to-tongue) than the teeth
TOOTH_EMBED_MM = 1.0  # teeth sit slightly sunk into the gum

# Arch centerline: a front curve of radius ARC_R_MM spanning ARC_DEG degrees,
# then straight sides that splay out slightly toward the molars.
ARC_DEG = 70.0
ARC_R_MM = 20.0

TABLE_TOP_M = 0.005  # top of Den-Bot's `table` prop


def centerline(s: float) -> tuple[float, float, float]:
    """Point (x, y) and travel heading at arc length s (mm) along the left half.

    Starts at the midline front (0, 0) heading +y and curves back toward -x.
    """
    theta_end = math.radians(ARC_DEG)
    arc_len = ARC_R_MM * theta_end
    if s <= arc_len:
        th = s / ARC_R_MM
        x = -ARC_R_MM * (1 - math.cos(th))
        y = ARC_R_MM * math.sin(th)
        heading = math.atan2(math.cos(th), -math.sin(th))
        return x, y, heading
    x0 = -ARC_R_MM * (1 - math.cos(theta_end))
    y0 = ARC_R_MM * math.sin(theta_end)
    dx, dy = -math.sin(theta_end), math.cos(theta_end)
    rest = s - arc_len
    return x0 + dx * rest, y0 + dy * rest, math.atan2(dy, dx)


def layout_half() -> list[dict]:
    """Tooth centers for one side (real size, mm, jaw-local frame)."""
    out = []
    s = GAP_MM / 2  # half a gap on each side of the midline
    for kind, w, d, h in TOOTH_TYPES:
        while True:
            x, y, heading = centerline(s + w / 2)
            if not out:
                # Central incisor: clear its mirror image across the midline by a full gap.
                a = rect_corners(x, -y, w + 2 * GAP_MM, d, -heading)
                if not rects_overlap(a, rect_corners(x, y, w, d, heading)):
                    break
                s += 0.05
                continue
            # On the curve the inner corners crowd together: slide the tooth
            # along the arch until it clears its neighbor by a full gap.
            prev = out[-1]
            a = rect_corners(prev["x"], prev["y"], prev["w"] + 2 * GAP_MM, prev["d"], prev["yaw"])
            b = rect_corners(x, y, w, d, heading)
            if not rects_overlap(a, b):
                break
            s += 0.05
        out.append({"kind": kind, "w": w, "d": d, "h": h, "x": x, "y": y, "yaw": heading})
        s += w + GAP_MM
    return out


def quat_z(yaw: float) -> list[float]:
    return [round(math.cos(yaw / 2), 6), 0.0, 0.0, round(math.sin(yaw / 2), 6)]


def rect_corners(cx, cy, w, d, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
        lx, ly = sx * w / 2, sy * d / 2
        pts.append((cx + lx * c - ly * s, cy + lx * s + ly * c))
    return pts


def rects_overlap(a, b) -> bool:
    """Separating-axis test for two convex quads."""
    for poly in (a, b):
        for i in range(4):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % 4]
            nx, ny = y2 - y1, x1 - x2
            pa = [nx * px + ny * py for px, py in a]
            pb = [nx * px + ny * py for px, py in b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


def _pt_seg(p, a, b):
    ax, ay = a; bx, by = b; px, py = p
    dx, dy = bx - ax, by - ay
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def poly_dist(a, b):
    """Shortest distance between two non-overlapping convex quads."""
    return min(min(_pt_seg(p, q[i], q[(i + 1) % 4]) for p in r for i in range(4))
               for r, q in ((a, b), (b, a)))


def min_gap(footprints):
    """Smallest gap (m) between neighboring teeth along the arch, and which pair."""
    by_num = {f[0]: f[3] for f in footprints}
    pairs = [(n, n + 1) for n in range(17, 32)]
    return min((poly_dist(by_num[a], by_num[b]), a, b) for a, b in pairs)


def build(scale: float, center: tuple[float, float], yaw_deg: float):
    half = layout_half()
    teeth = []
    for num, t in zip(LEFT_NUMBERS, half):
        teeth.append({**t, "num": num})
    for num, t in zip(RIGHT_NUMBERS, half):  # mirror across y = 0
        teeth.append({**t, "num": num, "y": -t["y"], "yaw": -t["yaw"]})
    teeth.sort(key=lambda t: t["num"])

    # Center the jaw's footprint on `center`, then rotate by yaw_deg.
    xs = [t["x"] for t in teeth]
    mid_x = (max(xs) + min(xs)) / 2
    rot = math.radians(yaw_deg)
    cr, sr = math.cos(rot), math.sin(rot)

    def place(t):
        lx, ly = (t["x"] - mid_x) * scale / 1000, t["y"] * scale / 1000
        return center[0] + lx * cr - ly * sr, center[1] + lx * sr + ly * cr, t["yaw"] + rot

    gum_props, tooth_props, footprints = [], [], []
    gum_h = GUM_HEIGHT_MM * scale / 1000
    for t in teeth:
        px, py, yaw = place(t)
        w, d, h = (v * scale / 1000 for v in (t["w"], t["d"], t["h"]))
        g = GAP_MM * scale / 1000
        gum_props.append({
            "name": f"gum_{t['num']}",
            "type": "cube",
            "size": 1,
            "fixed": True,
            "color": GUM_PINK,
            "position": [round(px, 5), round(py, 5), round(TABLE_TOP_M + gum_h / 2, 5)],
            "orientation_wxyz": quat_z(yaw),
            # Longer than the tooth + gap so neighboring gum segments overlap
            # into one continuous ridge.
            "scale": [round(w + 2 * g + 0.4 * d, 5), round(d + GUM_EXTRA_DEPTH_MM * scale / 1000, 5), round(gum_h, 5)],
        })
        status, color = CONDITION.get(t["num"], ("healthy", HEALTHY))
        z = TABLE_TOP_M + gum_h - TOOTH_EMBED_MM * scale / 1000 + h / 2
        tooth_props.append({
            "name": f"tooth_{t['num']}",
            "type": "cube",
            "size": 1,
            "fixed": True,
            "color": color,
            "position": [round(px, 5), round(py, 5), round(z, 5)],
            "orientation_wxyz": quat_z(yaw),
            "scale": [round(w, 5), round(d, 5), round(h, 5)],
        })
        footprints.append((t["num"], t["kind"], status, rect_corners(px, py, w, d, yaw), color))
    return gum_props, tooth_props, footprints


def check(tooth_props, footprints):
    statuses = [f[2] for f in footprints]
    assert len(tooth_props) == 16, len(tooth_props)
    assert statuses.count("healthy") == 13, statuses
    assert statuses.count("minor") == 2, statuses
    assert statuses.count("cavity") == 1, statuses
    for i in range(len(footprints)):
        for j in range(i + 1, len(footprints)):
            if rects_overlap(footprints[i][3], footprints[j][3]):
                raise SystemExit(f"teeth {footprints[i][0]} and {footprints[j][0]} overlap")


def write_svg(path: Path, gum_props, footprints):
    allpts = [p for f in footprints for p in f[3]]
    minx = min(p[0] for p in allpts) - 0.02
    maxx = max(p[0] for p in allpts) + 0.02
    miny = min(p[1] for p in allpts) - 0.02
    maxy = max(p[1] for p in allpts) + 0.02
    px_per_m = 3000
    W, H = (maxy - miny) * px_per_m, (maxx - minx) * px_per_m

    # Top-down view: screen-right = -y (patient's right), screen-up = +x (front).
    def to_px(x, y):
        return (maxy - y) * px_per_m, (maxx - x) * px_per_m

    def rgb(c):
        return "rgb({},{},{})".format(*(int(v * 255) for v in c))

    parts = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.0f}" height="{H + 40:.0f}" '
             f'font-family="sans-serif" font-size="11">',
             f'<rect width="100%" height="100%" fill="#f4f4f4"/>']
    for g in gum_props:
        cx, cy = g["position"][:2]
        w, d = g["scale"][:2]
        yaw = 2 * math.atan2(g["orientation_wxyz"][3], g["orientation_wxyz"][0])
        pts = " ".join("{:.1f},{:.1f}".format(*to_px(*p)) for p in rect_corners(cx, cy, w, d, yaw))
        parts.append(f'<polygon points="{pts}" fill="{rgb(GUM_PINK)}"/>')
    for num, _kind, _status, corners, color in footprints:
        pts = " ".join("{:.1f},{:.1f}".format(*to_px(*p)) for p in corners)
        parts.append(f'<polygon points="{pts}" fill="{rgb(color)}" stroke="#333" stroke-width="1"/>')
        cx = sum(p[0] for p in corners) / 4
        cy = sum(p[1] for p in corners) / 4
        tx, ty = to_px(cx, cy)
        fill = "#fff" if color == CAVITY else "#000"
        parts.append(f'<text x="{tx:.1f}" y="{ty + 4:.1f}" text-anchor="middle" fill="{fill}">{num}</text>')
    parts.append(f'<text x="8" y="{H + 25:.0f}">Top-down. Front (incisors, +x) at top. '
                 f'Patient\'s left (+y) on screen-left. White=healthy, grey=minor, black=cavity.</text>')
    parts.append("</svg>")
    path.write_text("\n".join(parts), encoding="utf-8")


def build_config(jaw_props, center):
    base = json.loads((ROOT / "machine-configs" / "den-bot.backup.json").read_text(encoding="utf-8"))
    cfg = copy.deepcopy(base)
    drop_obstacles = {"red-bin", "blue-bin", "clear-bin"}
    cfg["components"] = [c for c in cfg["components"] if c["name"] not in drop_obstacles]
    for comp in cfg["components"]:
        if comp["name"] == "sim-world":
            kept = [p for p in comp["attributes"]["props"] if p["name"] == "table"]
            comp["attributes"]["props"] = kept + jaw_props
        if comp["name"] == "scene-cam":
            comp["attributes"]["target"] = [center[0], center[1], 0.03]
            comp["frame"]["translation"] = {"x": round(center[0] * 1000 + 450, 1),
                                            "y": round(center[1] * 1000 - 350, 1), "z": 450}
    return cfg


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scale", type=float, default=3.0, help="size vs. a real jaw (default 3)")
    ap.add_argument("--center", type=float, nargs=2, default=[0.5, 0.0], metavar=("X", "Y"),
                    help="jaw center on the table, meters (default 0.5 0)")
    ap.add_argument("--yaw-deg", type=float, default=0.0, help="rotate the jaw about z (default 0)")
    args = ap.parse_args()

    gum, teeth, footprints = build(args.scale, tuple(args.center), args.yaw_deg)
    check(teeth, footprints)
    jaw = gum + teeth

    (ROOT / "scenes").mkdir(exist_ok=True)
    (ROOT / "scenes" / "lower_jaw.props.json").write_text(json.dumps(jaw, indent=2) + "\n", encoding="utf-8")
    write_svg(ROOT / "scenes" / "lower_jaw_preview.svg", gum, footprints)

    xs = [p[0] for f in footprints for p in f[3]]
    ys = [p[1] for f in footprints for p in f[3]]
    print(f"scale {args.scale}x: {len(gum)} gum segments, {len(teeth)} teeth "
          f"(13 healthy, 2 minor, 1 cavity), no overlaps")
    g, a, b = min_gap(footprints)
    print(f"smallest gap: {g * 1000:.1f} mm (tooth_{a}/tooth_{b})")
    print(f"footprint: {(max(ys) - min(ys)) * 100:.1f} cm wide x {(max(xs) - min(xs)) * 100:.1f} cm deep")
    for num, kind, status, _c, _col in footprints:
        if status != "healthy":
            print(f"  tooth_{num} ({kind.replace('_', ' ')}): {status}")
    print("wrote scenes/lower_jaw.props.json, scenes/lower_jaw_preview.svg (machine config: run gen_scene.py)")


if __name__ == "__main__":
    main()
