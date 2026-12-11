# Den-Bot head model

A 3D head for Den-Bot, built from the sketch `sketch_teeth_with_head.jpeg`.

| Isometric side view | Rendered view |
|---|---|
| ![isometric](renders/head_isometric.png) | ![rendered](renders/head_perspective.png) |

## Design
- **Two parallel sets of teeth.** The lower set is Den-Bot's existing 3x-size arch (`gum_17..32`, `tooth_17..32`), and the model leaves it exactly where it is. The new upper set (`upper_gum_1..16`, `upper_tooth_1..16`) is a mirror of the lower set about the plane z = 0.93 m, so the two biting surfaces are parallel.
- **Big mouth gap.** The gap between the incisal tips is 240 mm (lower tips at z 0.810, upper tips at z 1.050). The mouth is open at the front and both sides and closed only at the back (throat/neck), like the sketch. Two Robotiq 2F-85 gripper envelopes (163 × 75 × 149 mm) fit side by side with 46 mm clearance above and below. They're drawn as orange outlines in the renders as a check only and aren't part of the model.
- **Stand.** A base plate, pole and top plate sit behind the neck, as in the sketch.
- **Fits the existing scene.** The head stays clear of the table edge, the tray, both UR5e bases (y = ±0.42 m) and the lamp. The top of the cranium is at z 1.46 m, below `top-cam` at 1.50 m. Because the head now sits above the teeth, `top-cam` would see the cranium instead of the teeth.

## Files
- `den_bot_head.obj` / `.mtl`: the new head parts only. Den-Bot world frame, metres, coloured per part.
- `den_bot_head.stl`: the same parts in millimetres, for CAD or printing.
- `renders/`: the two views above.
- `build_head.py`: regenerates everything. Run `python3 head_model/build_head.py` (needs numpy and Pillow).

The Viam machine config is not modified. The existing scene in the renders (table, tray, lower teeth) is a read-only copy for context.
