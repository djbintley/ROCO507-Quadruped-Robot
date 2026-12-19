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
| Four-beat crawl | Working | Working (0.321 m in 8 s trial) |
| Diagonal trot | Working | Working (0.986 m in 8 s trial) |
| IMU body levelling (`level`) | Working (vertical roll/pitch levelling and ±15° yaw stabilization) | Host closed-loop check; tilted-floor test added to `verify_r4.py` |
| Front-left paw wave | Working | Working |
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
- **Tap Circle**: cycle between `crawl` (default), `trot` and `level` (IMU body levelling).
- **In `level` mode**: operates hands-free without holding L2; push **Left stick up/down** to adjust and hold the target chassis height.
- **Tap X** (with L2 held): settle, brace on three feet, and wave the front-left paw twice.
- **Hold Square** (with L2 held): crouch and trigger one standing jump (release before push-off to cancel).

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
