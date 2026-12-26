# ROCO507 – Quadrupedal Table

A 3D-printed, 12-servo direct-drive quadruped robot (**R4**) with an upper carrying tray, controlled wirelessly from a DualShock 4 gamepad via an ESP32 and PCA9685.

![R4 quadruped CAD render at the joint-zero assembly pose](docs/images/neutral_overview.png)

*CAD render of the R4 quadruped in the joint-zero assembly pose. See the [R4 field film](media/R4-Field-Film.mp4) (51 MB MP4) for footage of the project.*

[Technical Video](https://youtu.be/mAX5C6jd4pY)

[R4 Says Hi!](https://youtu.be/apeSeQHiwc4)

## Project status

| Capability | Physical robot | MuJoCo simulation |
|---|---|---|
| 12-joint calibration & NVS profile | All 12 joints commissioned and saved on ESP32 ([calibration readback](docs/r4_servo_calibration.json)) | Uses CAD joint frames and 6 V MG996R torque–speed model |
| Four-beat crawl | Working (updated 104 mm / 34 mm step gait; hardware trial pending) | Working (2.50 s cycle, 104 mm step, 34 mm lift, direction-locked McGhee-Frank order, gyro yaw assist) |
| Diagonal trot | Working (updated 88 mm / 28 mm lift gait; hardware trial pending) | Working (1.65 s cycle, 88 mm step, 28 mm lift, 74% duty overlap, 429 ms swing) |
| Transverse gallop | Implemented in firmware (hardware trial pending) | Working (1.35 s cycle, 88 mm step, 25 mm lift, 72% duty, asymmetric beat mirrored for reverse) |
| IMU body levelling (`level`) | Working (vertical roll/pitch levelling and ±15° yaw stabilisation) | 3D Euler-rate filter; host closed-loop check and tilted-floor test verified |
| Stumble/fall recovery & tilt cut-off | Implemented in firmware (Belly sit-up, Outward/Inward knee recovery, `>55°` tilt hold; hardware trial pending) | Verified closed-loop in MuJoCo (`2.205 kg` w/ lid, `0.85 Nm` MG996R); requires 6 V rail |
| Front-left paw wave | Working | Working |
| Dance routine (`R1`) | Implemented in firmware (hardware trial pending) | Working (14.08 s routine with safe tripod abort on L2 release) |
| Standing jump | Implemented in firmware; attempted on hardware, not yet successful | Studied in simulation during development (study scripts not included here) |
| Stair climb, descent & self-righting | Simulation only | Working ([simulation guide](simulation/README.md)) |
| TPU foot socks | Printed in 95A TPU and fit well | — |

## Repository map

| Folder | Contents | Start here |
|---|---|---|
| `firmware/R4_Arduino/` | ESP32 + Bluepad32 C++ firmware (motion, IK, calibration, PCA9685) | [firmware/R4_Arduino/README.md](firmware/R4_Arduino/README.md) |
| `docs/` | Hardware summary, illustrated assembly guide, commissioning guide, calibration JSON | [docs/commissioning.md](docs/commissioning.md) |
| `simulation/` | Interactive MuJoCo test-drive viewer, 16-trial validator, scene XML, STL meshes | [simulation/README.md](simulation/README.md) |
| `cad/` | Editable SolidCraft (`.sc`) and STEP parts for Chassis, Hip, Upper, Lower, and TPU foot sock | [cad/README.md](cad/README.md) |
| `tools/MPU6050_Visualizer/` | Standalone MPU6050 I²C bench diagnostic sketch and browser viewer | [tools/MPU6050_Visualizer/README.md](tools/MPU6050_Visualizer/README.md) |
| `media/` | Project field film | [media/R4-Field-Film.mp4](media/R4-Field-Film.mp4) |

## Suggested reading order

1. This overview (`README.md`)
2. [Firmware architecture and serial commands](firmware/R4_Arduino/README.md)
3. [Hardware summary](docs/hardware.md) and [commissioning and driving guide](docs/commissioning.md)
4. [MuJoCo simulation guide](simulation/README.md)
5. [CAD parts and print settings](cad/README.md)

## DualShock 4 controls

- **Hold L2**: deadman walk enable (both sticks must be centred before L2 is pressed).
- **Left stick**: walk forward/backward, strafe left/right, or blend diagonally.
- **Right stick (horizontal)**: turn on the spot or steer while walking.
- **Tap Circle**: cycle between `crawl` (default), `trot`, `gallop` and `level` (IMU body levelling).
- **In `level` mode**: operates hands-free without holding L2; push **Left stick up/down** to adjust and hold the target chassis height.
- **Tap X** (with L2 held): settle, brace on three feet and wave the front-left paw twice.
- **Tap R1** (with L2 held): run the 14.08 s dance routine (double bounce, sway and hip-twist groove, braced front-left and front-right paw taps, play-bow with wag); releasing L2 mid-lift lowers the raised paw back to its braced tripod before standing.
- **Tap Triangle** (with L2 held): run IMU-selected recovery (belly sit-up, outward knee-buckle or inward belly-unfold); release L2 to pause.
- **Hold Square** (with L2 held): crouch and trigger one standing jump (release before push-off to cancel).
- **Automatic `> 55°` tilt cut-off**: freezes servos calmly if tipped past `55°` for `0.35 s`; right the robot (`< 25°` for `0.5 s`), release L2, then hold L2 to return to stand.

## Building the firmware

The firmware uses the **ESP32 + Bluepad32** Arduino board package (version 4.1.0, board **ESP32 Dev Module**, FQBN `esp32-bluepad32:esp32:esp32`).

- **Arduino IDE**: open [firmware/R4_Arduino/R4_Arduino.ino](firmware/R4_Arduino/R4_Arduino.ino), keep the `include/` and `src/` folders beside it, select **ESP32 Dev Module** under **ESP32 + Bluepad32**, and click **Verify**.
- **Arduino CLI** (compiles only; does not upload):

```powershell
arduino-cli compile --fqbn esp32-bluepad32:esp32:esp32 firmware/R4_Arduino
```

## Running the simulation

Tested with CPython 3.12 (x64) on Windows:

```powershell
pip install -r simulation/requirements.txt
python simulation/test_drive.py
```

See [simulation/README.md](simulation/README.md) for keyboard controls and measured trial results.

## Licence

All rights reserved. No licence is granted for reuse.
