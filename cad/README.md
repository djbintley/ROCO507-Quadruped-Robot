# R4 CAD parts

## Contents

- [`parts/`](parts/) — Editable SolidCraft (`.sc`) part histories and STEP (`.step`) exports for the four structural parts: `Chassis`, `Hip`, `Upper`, and `Lower`.
- [`tpu-foot-sock/`](tpu-foot-sock/) — Editable SolidCraft model (`.sc`), printable `.stl`, preview image, and print notes for the stretch-on 95A TPU grip sock ([tpu-foot-sock/README.md](tpu-foot-sock/README.md)).

The links measure 130 mm from pitch to knee and from knee to foot centre. The pitch pivot sits 65 mm outward and 42 mm below yaw. The STEP export for `Lower` uses the smooth Ø36 mm foot ball envelope (printed parts used tapered stippling up to 0.55 mm high, and the physical robot also uses the TPU grip socks).

For full step-by-step build instructions, see the [R4 assembly guide](../docs/assembly-guide.md).

## Parts and fasteners

| Item | Count | Use |
|---|---:|---|
| Chassis | 1 | Open carrying tray with four integral yaw mounts |
| Hip, upper and lower | 4 each | Same parts at each corner |
| MG996R, metal horn, 8 × 22 × 7 bearing | 12 each | Direct drive with integral Ø8.05 journal |
| M3 × 10 mm button-head screw | 48 | Two opposing servo flange eyes and two horn holes per motor |
| M3 hex nut, 5.5 mm across flats | 48 | One per M3 screw |
| Supplied spline-centre screw | 12 | Use the servo's matching screw |

The screw envelope assumes a 5.7 mm head diameter. Confirm actual horn holes accept M3, and that the tightened nut has full thread engagement.

## CAD travel

| Joint | Single-axis sampled clearance range | Limiter |
|---|---|---|
| Yaw | −84° to +84°, 0.21 mm at endpoints | Hip meets tray at ±85°. Assembly limits are ±80°. |
| Pitch | −90° to +90° | Stated motor endpoints with yaw and knee neutral |
| Knee | −90° to +90° | Stated motor endpoints with yaw and pitch neutral |

Minimum sampled hard-part gap inside the assembly limits was approximately 0.38 mm (deliberate spline and bearing fits excluded). A +75° hip and +45° knee can put the lower link against the tray. Adjacent legs yawed 65° towards one another with −50° pitch can touch. Positive pitch swings a straight leg inward. Physical limits require the wired prototype.

## Print settings

Start from a 0.4 mm nozzle PETG profile: 0.20 mm layer height, eight walls, sixteen top/bottom layers, 40% gyroid infill, normal supports, and a 5 mm brim. The chassis occupies 224.1 × 224.1 mm including brim. Remove supports from the open race entrances, keeper fingers, nut slots, and horn pockets before assembly.
