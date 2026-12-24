"""Den-Bot head: 3D model + renders.

Builds a head (per "teeth with head.jpeg") around Den-Bot's EXISTING lower dental
set, adds a parallel upper set, and leaves a mouth gap wide/tall enough for both
Robotiq 2F-85 grippers at once.

All coordinates are Den-Bot world frame, metres (same as the Viam sim-world props).
The existing scene (table, tray, lower teeth/gums 17-32) is reproduced read-only for
context and is NOT part of the exported head model.

Outputs (next to this file):
  den_bot_head.obj / .mtl   new head parts, world frame, metres, coloured
  den_bot_head.stl          new head parts, millimetres (for printing / CAD)
  renders/head_isometric.png
  renders/head_perspective.png

Run:  python3 head_model/build_head.py      (needs numpy + Pillow)
"""
import os
import struct

import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))

# ---------------------------------------------------------------------------
# Existing Den-Bot set (copied verbatim from the machine config; not modified)
# ---------------------------------------------------------------------------
LOWER = {  # universal tooth number: (x, y, gum_scale, tooth_z, tooth_scale)
    17: (0.35734, 0.10991, (0.0534, 0.0405), 0.78675, (0.03, 0.0285, 0.0195)),
    18: (0.39202, 0.09729, (0.0555, 0.042), 0.7875, (0.0315, 0.03, 0.021)),
    19: (0.4281, 0.08415, (0.0576, 0.0435), 0.78825, (0.033, 0.0315, 0.0225)),
    20: (0.45911, 0.07287, (0.0426, 0.036), 0.789, (0.021, 0.024, 0.024)),
    21: (0.48463, 0.06358, (0.042, 0.0345), 0.78975, (0.021, 0.0225, 0.0255)),
    22: (0.5111, 0.05347, (0.042, 0.0345), 0.7935, (0.021, 0.0225, 0.033)),
    23: (0.53271, 0.03486, (0.0363, 0.0315), 0.79125, (0.0165, 0.0195, 0.0285)),
    24: (0.54266, 0.01207, (0.0342, 0.03), 0.7905, (0.015, 0.018, 0.027)),
    25: (0.54266, -0.01207, (0.0342, 0.03), 0.7905, (0.015, 0.018, 0.027)),
    26: (0.53271, -0.03486, (0.0363, 0.0315), 0.79125, (0.0165, 0.0195, 0.0285)),
    27: (0.5111, -0.05347, (0.042, 0.0345), 0.7935, (0.021, 0.0225, 0.033)),
    28: (0.48463, -0.06358, (0.042, 0.0345), 0.78975, (0.021, 0.0225, 0.0255)),
    29: (0.45911, -0.07287, (0.0426, 0.036), 0.789, (0.021, 0.024, 0.024)),
    30: (0.4281, -0.08415, (0.0576, 0.0435), 0.78825, (0.033, 0.0315, 0.0225)),
    31: (0.39202, -0.09729, (0.0555, 0.042), 0.7875, (0.0315, 0.03, 0.021)),
    32: (0.35734, -0.10991, (0.0534, 0.0405), 0.78675, (0.03, 0.0285, 0.0195)),
}
GUM_Z, GUM_H = 0.765, 0.03
TABLE_TOP = 0.75

# ---------------------------------------------------------------------------
# Design parameters
# ---------------------------------------------------------------------------
MIRROR_Z = 0.93          # upper set = lower set mirrored about this plane (parallel)
# -> lower incisal tips 0.810, upper incisal tips 1.050: 0.24 m vertical gap
GRIPPER = (0.163, 0.075, 0.149)   # Robotiq 2F-85 envelope (length, thickness, open span)
CRANIUM_C, CRANIUM_R = (0.36, 0.0, 1.27), (0.27, 0.235, 0.19)   # top 1.46 < top-cam 1.50

C_SKIN = (0.90, 0.78, 0.68)
C_SKIN_D = (0.80, 0.66, 0.56)
C_LIP = (0.78, 0.45, 0.45)
C_EYE = (0.15, 0.17, 0.20)
C_STAND = (0.45, 0.48, 0.52)
C_GRIP = (0.98, 0.55, 0.12)
C_GUM = (0.93, 0.55, 0.60)      # Den-Bot gum colour
C_TOOTH = (0.95, 0.95, 0.92)    # healthy
EXISTING_TOOTH_COLOR = {20: (0.55, 0.55, 0.55), 29: (0.55, 0.55, 0.55),  # minor problem
                        24: (0.05, 0.05, 0.05)}                          # cavity


# ---------------------------------------------------------------------------
# Mesh helpers: each part = (name, color, verts Nx3, faces Mx3, is_new)
# ---------------------------------------------------------------------------
def box(center, size):
    c, s = np.array(center, float), np.array(size, float) / 2
    v = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * s + c
    f = [[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1],
         [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]]
    return v, np.array(f)


def ellipsoid(center, radii, n=40, zmin=None):
    th = np.linspace(0, np.pi, n + 1)
    ph = np.linspace(0, 2 * np.pi, 2 * n + 1)[:-1]
    T, P = np.meshgrid(th, ph, indexing="ij")
    v = np.stack([np.sin(T) * np.cos(P), np.sin(T) * np.sin(P), np.cos(T)], -1)
    v = v * np.array(radii) + np.array(center)
    if zmin is not None:
        v[..., 2] = np.maximum(v[..., 2], zmin)  # flat-cut bottom
    m = 2 * n
    v = v.reshape(-1, 3)
    f = []
    for i in range(n):
        for j in range(m):
            a, b = i * m + j, i * m + (j + 1) % m
            c, d = a + m, b + m
            f += [[a, c, b], [b, c, d]]
    return v, np.array(f)


def extrude(poly_xy, z0, z1):
    """Prism from a simple polygon (fan-triangulated from its centroid)."""
    p = np.asarray(poly_xy, float)
    n = len(p)
    cen = p.mean(0)
    v = np.vstack([np.c_[p, np.full(n, z0)], np.c_[p, np.full(n, z1)],
                   [[*cen, z0], [*cen, z1]]])
    f = []
    for i in range(n):
        j = (i + 1) % n
        f += [[i, j, n + j], [i, n + j, n + i], [2 * n, j, i], [2 * n + 1, n + i, n + j]]
    return v, np.array(f)


def wall(path_xy, offset_in, offset_out, z0, z1, normals):
    """Band of thickness between two offsets along a polyline (U-shaped lip)."""
    p = np.asarray(path_xy, float)
    a = p + normals * offset_in
    b = p + normals * offset_out
    poly = np.vstack([b, a[::-1]])
    n = len(poly)
    v = np.vstack([np.c_[poly, np.full(n, z0)], np.c_[poly, np.full(n, z1)]])
    f = []
    k = len(p)
    for i in range(n):
        j = (i + 1) % n
        f += [[i, j, n + j], [i, n + j, n + i]]
    for i in range(k - 1):  # caps: quads between outer i and inner i
        o0, o1 = i, i + 1
        i0, i1 = n - 1 - i, n - 2 - i
        f += [[o0, i1, o1], [o0, i0, i1], [n + o0, n + o1, n + i1], [n + o0, n + i1, n + i0]]
    return v, np.array(f)


def mesh(vertices, faces):
    return np.asarray(vertices, float), np.asarray(faces)


# ---------------------------------------------------------------------------
# Build the scene
# ---------------------------------------------------------------------------
parts = []


def add(name, color, vf, new=True):
    parts.append((name, color, vf[0], vf[1], new))


def mz(z):
    return 2 * MIRROR_Z - z


# --- existing context (read-only copy of Den-Bot props) ---
add("table", (0.93, 0.94, 0.95), box((0.5, 0, 0.73), (0.9, 1.3, 0.04)), new=False)
for i, (x, y) in enumerate([(0.08, 0.62), (0.92, 0.62), (0.08, -0.62), (0.92, -0.62)]):
    add(f"table_leg_{i}", (0.62, 0.64, 0.67), box((x, y, 0.355), (0.05, 0.05, 0.71)), new=False)
for name, c, pos, sc in [
    ("tray", (0.80, 0.82, 0.85), (0.76, 0, 0.754), (0.2, 0.44, 0.008)),
    ("tray_rim_front", (0.70, 0.72, 0.75), (0.858, 0, 0.762), (0.006, 0.44, 0.016)),
    ("tray_rim_back", (0.70, 0.72, 0.75), (0.662, 0, 0.762), (0.006, 0.44, 0.016)),
    ("brush", (0.3, 0.6, 0.9), (0.715, -0.04, 0.767), (0.02, 0.15, 0.018)),
    ("gold_tooth", (0.9, 0.75, 0.2), (0.715, 0.07, 0.7715), (0.015, 0.018, 0.027)),
    ("crown_1", C_TOOTH, (0.715, 0.17, 0.771), (0.024, 0.027, 0.026)),
    ("crown_2", C_TOOTH, (0.715, 0.12, 0.771), (0.024, 0.027, 0.026)),
]:
    add(name, c, box(pos, sc), new=False)
for k, (x, y, gs, tz, ts) in LOWER.items():
    add(f"gum_{k}", C_GUM, box((x, y, GUM_Z), (*gs, GUM_H)), new=False)
    add(f"tooth_{k}", EXISTING_TOOTH_COLOR.get(k, C_TOOTH), box((x, y, tz), ts), new=False)

# --- NEW: upper set, exact mirror of the lower set -> parallel occlusal planes ---
for k, (x, y, gs, tz, ts) in LOWER.items():
    u = 33 - k  # universal numbering: 17<->16 ... 32<->1 (same side, same position)
    add(f"upper_gum_{u}", C_GUM, box((x, y, mz(GUM_Z)), (*gs, GUM_H)))
    add(f"upper_tooth_{u}", C_TOOTH, box((x, y, mz(tz)), ts))

# --- arch path (for lips / jaw bands) ---
keys = sorted(LOWER)
arch = np.array([[LOWER[k][0], LOWER[k][1]] for k in keys])
back_x = 0.31
arch = np.vstack([[back_x, arch[0, 1]], arch, [back_x, arch[-1, 1]]])
tang = np.gradient(arch, axis=0)
nrm = np.c_[tang[:, 1], -tang[:, 0]]
nrm /= np.linalg.norm(nrm, axis=1, keepdims=True)
sgn = np.sign(np.sum(nrm * (arch - [0.30, 0.0]), axis=1))
nrm *= np.where(sgn == 0, 1, sgn)[:, None]
LIP_IN, LIP_OUT = 0.040, 0.062

# --- NEW: lower jaw (mandible) band around the existing lower arch + chin ---
LIP_TOP = 0.782  # lip band stops at the gum line so the crowns stay visible
add("mandible", C_SKIN, wall(arch, LIP_IN, LIP_OUT, TABLE_TOP, LIP_TOP, nrm))
add("lower_lip", C_LIP, wall(arch[3:-3], LIP_IN, LIP_OUT + 0.004, LIP_TOP, LIP_TOP + 0.01, nrm[3:-3]))
add("chin", C_SKIN, box((0.625, 0, 0.7655), (0.05, 0.16, 0.031)))

# --- NEW: upper jaw (maxilla) band + palate, mirrored ---
add("upper_jaw", C_SKIN, wall(arch, LIP_IN, LIP_OUT, mz(LIP_TOP), mz(TABLE_TOP), nrm))
add("upper_lip", C_LIP, wall(arch[3:-3], LIP_IN, LIP_OUT + 0.004, mz(LIP_TOP + 0.01), mz(LIP_TOP), nrm[3:-3]))
outer = arch + nrm * (LIP_OUT - 0.006)  # tucked inside the jaw band (no coplanar faces)
add("palate", C_SKIN_D, extrude(outer, mz(LIP_TOP) + 0.004, 1.15))
add("maxilla", C_SKIN, box((0.47, 0, 1.175), (0.26, 0.28, 0.07)))

# --- NEW: cranium + face ---
add("cranium", C_SKIN, ellipsoid(CRANIUM_C, CRANIUM_R, n=48, zmin=1.165))
for s in (1, -1):
    add(f"eye_{'l' if s > 0 else 'r'}", C_EYE, ellipsoid((0.60, s * 0.085, 1.32), (0.02, 0.035, 0.018), n=16))
    add(f"ear_{'l' if s > 0 else 'r'}", C_SKIN_D, ellipsoid((0.33, s * 0.232, 1.27), (0.05, 0.018, 0.075), n=20))
add("brow", C_SKIN_D, box((0.575, 0, 1.36), (0.07, 0.22, 0.02)))
nose_v = [(0.60, 0.02, 1.335), (0.60, -0.02, 1.335), (0.69, 0, 1.20),
          (0.60, 0.038, 1.16), (0.60, -0.038, 1.16), (0.66, 0, 1.16)]
nose_f = [[0, 2, 1], [0, 3, 2], [1, 2, 4], [3, 5, 2], [4, 2, 5], [3, 4, 5]]
add("nose", C_SKIN, mesh(nose_v, nose_f))

# --- NEW: back of mouth (throat), neck, stand (per sketch) ---
add("throat", C_SKIN_D, box((0.29, 0, 0.955), (0.04, 0.30, 0.41)))
add("neck", C_SKIN, box((0.235, 0, 0.955), (0.09, 0.20, 0.41)))
add("stand_base", C_STAND, box((0.13, 0, 0.7575), (0.11, 0.20, 0.015)))
add("stand_pole", C_STAND, box((0.135, 0, 0.94), (0.03, 0.03, 0.35)))
add("stand_top", C_STAND, box((0.135, 0, 1.125), (0.11, 0.16, 0.02)))

# --- clearance check: two 2F-85 grippers side by side, inserted from the front ---
GRIP_PARTS = []
for s in (1, -1):
    c = (0.50, s * 0.07, MIRROR_Z)
    GRIP_PARTS.append(c)  # drawn as outlines (overlay) so the teeth stay visible


def check_clearance():
    lower_top = max(tz + ts[2] / 2 for (_, _, _, tz, ts) in LOWER.values())
    upper_bot = mz(lower_top)
    gap = upper_bot - lower_top
    g_lo, g_hi = MIRROR_Z - GRIPPER[2] / 2, MIRROR_Z + GRIPPER[2] / 2
    assert g_lo > lower_top and g_hi < upper_bot, "grippers collide with teeth"
    return lower_top, upper_bot, gap, g_lo - lower_top


# ---------------------------------------------------------------------------
# Export
# ---------------------------------------------------------------------------
def export(new_parts):
    obj, mtl = os.path.join(HERE, "den_bot_head.obj"), os.path.join(HERE, "den_bot_head.mtl")
    with open(mtl, "w") as fm, open(obj, "w") as fo:
        fo.write("# Den-Bot head, world frame (metres). Existing lower set not included.\n")
        fo.write("mtllib den_bot_head.mtl\n")
        base = 1
        for name, col, v, f, _ in new_parts:
            fm.write(f"newmtl {name}\nKd {col[0]:.3f} {col[1]:.3f} {col[2]:.3f}\n\n")
            fo.write(f"o {name}\nusemtl {name}\n")
            fo.writelines(f"v {a:.5f} {b:.5f} {c:.5f}\n" for a, b, c in v)
            fo.writelines(f"f {i + base} {j + base} {k + base}\n" for i, j, k in f)
            base += len(v)
    tris = [v[f] * 1000.0 for _, _, v, f, _ in new_parts]
    tris = np.concatenate(tris)
    with open(os.path.join(HERE, "den_bot_head.stl"), "wb") as fs:
        fs.write(b"Den-Bot head (mm, Den-Bot world frame)".ljust(80, b" "))
        fs.write(struct.pack("<I", len(tris)))
        for t in tris:
            n = np.cross(t[1] - t[0], t[2] - t[0])
            n = n / (np.linalg.norm(n) or 1)
            fs.write(struct.pack("<12fH", *n, *t.ravel(), 0))
    return len(tris)


# ---------------------------------------------------------------------------
# Software renderer (z-buffer, Lambert + rim light, part outlines)
# ---------------------------------------------------------------------------
def look_at(eye, target, up=(0, 0, 1)):
    eye, target = np.array(eye, float), np.array(target, float)
    f = target - eye
    f /= np.linalg.norm(f)
    r = np.cross(f, up)
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    return eye, r, u, f


def projector(cam, W, H, ortho_scale=None, fov_deg=40, ss=1):
    eye, r, u, f = cam
    w, h = W * ss, H * ss
    focal = (h / 2) / np.tan(np.radians(fov_deg) / 2)

    def proj(V):
        rel = np.atleast_2d(V) - eye
        cx, cy, cz = rel @ r, rel @ u, rel @ f
        if ortho_scale:
            return w / 2 + cx * ortho_scale * ss, h / 2 - cy * ortho_scale * ss, cz
        return w / 2 + focal * cx / cz, h / 2 - focal * cy / cz, cz
    return proj


def draw_grippers(im, proj):
    d = ImageDraw.Draw(im)
    gcol = tuple(int(c * 255) for c in C_GRIP)
    for c in GRIP_PARTS:
        V, _ = box(c, GRIPPER)
        sx, sy, _ = proj(V)
        for i in range(8):
            for j in range(i + 1, 8):
                if bin(i ^ j).count("1") == 1:  # cube edge
                    d.line([(sx[i], sy[i]), (sx[j], sy[j])], fill=gcol, width=4)
    return im


def render(scene, cam, W, H, ortho_scale=None, fov_deg=40, ss=2):
    eye, r, u, f = cam
    w, h = W * ss, H * ss
    zbuf = np.full((h, w), np.inf)
    img = np.zeros((h, w, 3))
    pid = np.full((h, w), -1, int)
    L1 = np.array([0.5, -0.7, 0.9]); L1 /= np.linalg.norm(L1)
    L2 = np.array([-0.6, 0.5, 0.3]); L2 /= np.linalg.norm(L2)
    for p_i, (_, col, V, F, _) in enumerate(scene):
        sx, sy, cz = projector(cam, W, H, ortho_scale, fov_deg, ss)(V)
        if not ortho_scale and np.any(cz <= 0.01):
            continue
        col = np.array(col)
        for a, b, c in F:
            n = np.cross(V[b] - V[a], V[c] - V[a])
            nl = np.linalg.norm(n)
            if nl < 1e-12:
                continue
            n /= nl
            if n @ f > 0:   # face the camera (two-sided)
                n = -n
            shade = 0.38 + 0.55 * max(0, n @ L1) + 0.18 * max(0, n @ L2)
            x0, x1 = int(max(0, np.floor(min(sx[a], sx[b], sx[c])))), int(min(w - 1, np.ceil(max(sx[a], sx[b], sx[c]))))
            y0, y1 = int(max(0, np.floor(min(sy[a], sy[b], sy[c])))), int(min(h - 1, np.ceil(max(sy[a], sy[b], sy[c]))))
            if x1 < x0 or y1 < y0:
                continue
            X, Y = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
            d = (sy[b] - sy[c]) * (sx[a] - sx[c]) + (sx[c] - sx[b]) * (sy[a] - sy[c])
            if abs(d) < 1e-9:
                continue
            w0 = ((sy[b] - sy[c]) * (X - sx[c]) + (sx[c] - sx[b]) * (Y - sy[c])) / d
            w1 = ((sy[c] - sy[a]) * (X - sx[c]) + (sx[a] - sx[c]) * (Y - sy[c])) / d
            w2 = 1 - w0 - w1
            m = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
            if not m.any():
                continue
            z = w0 * cz[a] + w1 * cz[b] + w2 * cz[c]
            zb = zbuf[y0:y1 + 1, x0:x1 + 1]
            m &= z < zb
            zb[m] = z[m]
            img[y0:y1 + 1, x0:x1 + 1][m] = np.clip(col * shade, 0, 1)
            pid[y0:y1 + 1, x0:x1 + 1][m] = p_i
    # background gradient
    bg = np.linspace(0.97, 0.86, h)[:, None, None] * np.array([1, 1, 1.02])
    empty = pid < 0
    img[empty] = np.broadcast_to(bg, img.shape)[empty]
    # outlines where the part id changes
    edge = np.zeros_like(empty)
    edge[:-1] |= pid[:-1] != pid[1:]
    edge[:, :-1] |= pid[:, :-1] != pid[:, 1:]
    img[edge] *= 0.35
    im = Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8))
    return im.resize((W, H), Image.LANCZOS)


def font(size):
    for p in ("/System/Library/Fonts/Helvetica.ttc", "/Library/Fonts/Arial.ttf",
              "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"):
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def annotate(im, title, lines):
    d = ImageDraw.Draw(im)
    d.text((28, 22), title, fill=(30, 34, 40), font=font(34))
    y = 70
    for ln in lines:
        d.text((30, y), ln, fill=(60, 66, 74), font=font(20))
        y += 28
    d.rectangle([28, im.height - 50, 48, im.height - 30], fill=tuple(int(c * 255) for c in C_GRIP))
    d.text((58, im.height - 52), "Robotiq 2F-85 envelopes x2, outline only (clearance check, not part of model)",
           fill=(60, 66, 74), font=font(19))
    return im


def main():
    lower_top, upper_bot, gap, margin = check_clearance()
    new = [p for p in parts if p[4]]
    ntri = export(new)
    out = os.path.join(HERE, "renders")
    os.makedirs(out, exist_ok=True)
    scene = [p for p in parts if not p[0].startswith("table_leg")]
    info = [f"Upper set mirrored about z={MIRROR_Z:.2f} m: parallel to existing lower set (17-32 unchanged)",
            f"Mouth gap {gap * 1000:.0f} mm tall x open front & sides; 2 grippers side by side, "
            f"{margin * 1000:.0f} mm clearance above/below"]

    # isometric (orthographic, parallel projection) side view: 30 deg off the
    # head's right side, 8 deg elevation, so both tooth rows show through the open side
    az, el = np.radians(-60), np.radians(8)
    d = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    tgt = np.array([0.40, 0.0, 1.08])
    cam = look_at(tgt + d * 3, tgt)
    im = render(scene, cam, 1600, 1200, ortho_scale=1350)
    draw_grippers(im, projector(cam, 1600, 1200, ortho_scale=1350))
    annotate(im, "Den-Bot head - isometric side view", info).save(os.path.join(out, "head_isometric.png"))

    # regular perspective render, front three-quarter at mouth height
    cam = look_at((1.85, -0.95, 1.10), (0.42, 0.0, 1.03))
    im = render(scene, cam, 1600, 1200, fov_deg=36)
    draw_grippers(im, projector(cam, 1600, 1200, fov_deg=36))
    annotate(im, "Den-Bot head - rendered view", info).save(os.path.join(out, "head_perspective.png"))

    print(f"lower incisal top {lower_top:.4f} m, upper incisal bottom {upper_bot:.4f} m, gap {gap * 1000:.0f} mm")
    print(f"exported {len(new)} parts, {ntri} triangles; renders in {out}")


if __name__ == "__main__":
    main()
