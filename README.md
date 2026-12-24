# Dentist robot (Viam Sim Jam)

A simulated dentist robot for Viam's Sim Jam (Dec 11, 2026). It runs on Isaac Sim in Viam's cloud,
on the machine **Den-Bot** (hackathons org, location "Sim Jam"), with a UR5e arm, a Robotiq 2F-85
gripper, a wrist camera and a scene camera.

## Scene: lower jaw

![Top-down preview of the jaw](scenes/lower_jaw_preview.svg)

A simplified lower jaw sits on the table at about (0.5, 0) m, with the incisors facing +x:

- **Gum:** a pink horseshoe ridge that rises off the table (`gum_17` ... `gum_32`).
- **Teeth:** 16 box-shaped teeth with small gaps between them and an open middle where the tongue goes.
  They use Universal numbering for the lower jaw: `tooth_17` is the patient's left third molar,
  `tooth_24` and `tooth_25` are the central incisors, and `tooth_32` is the right third molar.
  The patient's left is +y.

| Color | Meaning | Teeth |
|---|---|---|
| White | Healthy | 13 others |
| Grey | Minor problem | `tooth_20`, `tooth_29` (second premolars) |
| Black | Cavity | `tooth_24` (lower left central incisor) |

Every piece is a fixed cube prop on the `sim-world` component (`viam-labs:isaac-sim:world`).

### Regenerate the jaw

You only need Python 3:

```
python scripts/gen_jaw.py                         # 3x real size (default)
python scripts/gen_jaw.py --scale 5               # bigger
python scripts/gen_jaw.py --center 0.45 0.1 --yaw-deg 15
```

This writes three files:
- `scenes/lower_jaw.props.json`: the jaw props
- `scenes/lower_jaw_preview.svg`: the top-down preview
- `machine-configs/den-bot.json`: Den-Bot's full config with the jaw in it, built from `machine-configs/den-bot.backup.json`

To load the result, open Den-Bot's **CONFIGURE** tab, switch to the JSON view, paste in `machine-configs/den-bot.json` and save.
Saving resets the cell.


## Team

- Zachary Vallarino
- Jiang Lin
- Eric Sanchez
- Abraham Mendoza
