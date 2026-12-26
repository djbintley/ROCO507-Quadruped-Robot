# R4 Firmware (`R4_Arduino`)

ESP32 firmware for the R4 quadruped, built with the **ESP32 + Bluepad32** Arduino board package (`esp32-bluepad32:esp32:esp32`, version 4.1.0). Arduino requires the sketch folder name (`R4_Arduino`) to match `R4_Arduino.ino`.

> Note: `R4_Arduino.ino` contains an `#ifdef QUADRUPED_R2` branch left over from an earlier R2 revision that is not included in this repository. The default build (without `-DQUADRUPED_R2`) compiles the R4 firmware.

## Data flow

```mermaid
flowchart LR
    DS4["DualShock 4 (Bluepad32)"] --> Input["R4Input (deadzone, deadman, edges)"]
    IMU["R4Imu (100 Hz MPU6050 filter)"] --> Motion["R4Motion (20 ms state machine)"]
    Input --> Motion
    Motion --> IK["R4Kinematics (legTarget IK)"]
    IK --> Pose["Validated 12-joint Pose"]
    Pose --> Servo["R4Servo (calibration & bounds)"]
    Servo --> HW["R4Hardware (PCA9685 I2C 0x40)"]
```

## Module structure

| Module | Files | Responsibility |
|---|---|---|
| Sketch entry | `R4_Arduino.ino` | Starts serial at 115200 baud, instantiates `r4::Robot`, and calls `begin()` / `update()`. |
| Top-level robot | `include/R4Robot.h`, `src/R4Robot.cpp` | Coordinates Bluepad32 callbacks, 100 Hz IMU polling, drift-free 20 ms (`50 Hz`) control ticks, USB serial calibration CLI, workspace travel verification (`checkWorkspace()` across crawl, trot, gallop, wave, dance, jump, level and recovery), and latched PCA9685 I²C fault handling. |
| IMU attitude | `include/R4Imu.h`, `src/R4Imu.cpp` | Polls the MPU6050 at `0x68`/`0x69` over I²C at 100 Hz, runs stationary-only resting gyro bias calibration, and fuses accelerometer gravity and gyro rate with a 3D Euler-rate complementary filter (`±85°` pitch clamp, 0.50 s time constant, adaptive `|a|` gating, 21 Hz DLPF) in the verified body frame (`+X` forward, `+Y` left, `+Z` up). |
| Controller input | `include/R4Input.h`, `src/R4Input.cpp` | Normalises DualShock 4 sticks with a 10% deadzone, enforces the 250 ms report timeout (100 ms during jump preparation), requires sticks centred with L2 released before arming, and latches edge events for wave (`X`), dance (`R1`), mode cycling (`Circle`), jump (`Square`) and recovery (`Triangle`). |
| Motion planner | `include/R4Motion.h`, `src/R4Motion.cpp` | State machine (`Off`, `Starting`, `Standing`, `Walking`, `Landing`, `Settling`, `Waving`, `Dancing`, `Lowering`, `JumpPreparing`, `Jumping`, `Levelling`, `Recovering`, `TiltCutoff`). Uses a wider standing stance (`-29.5°` pitch, `+43°` knee, `200.9 mm` foot span) and generates the 2.50 s four-beat crawl (104 mm step, 34 mm lift, direction-locked McGhee-Frank order, pre-swing weight shift, gyro yaw-heading assist), 1.65 s diagonal trot (88 mm step, 28 mm lift, 74% duty overlap, 429 ms swing), 1.35 s transverse gallop (88 mm step, 25 mm lift, 72% duty, asymmetric forward/reverse beat, symmetric turn offsets, gyro yaw-heading assist), hands-free 3-axis IMU body stabilisation, 8.25 s front-left paw wave, 14.08 s dance routine with safe tripod abort, timed standing jump, smooth recoveries (Belly sit-up, Outward knee-buckle, Inward belly-unfold) and safe `>55°` tilt cut-off (stays active even if `level` is unavailable). |
| Inverse kinematics | `include/R4Kinematics.h`, `src/R4Kinematics.cpp` | Analytical leg IK (`legTarget`) in the yaw-axis frame for 130 mm upper/lower links, 65 mm radial hip offset, and 42 mm vertical drop. |
| Servo calibration | `include/R4Servo.h`, `src/R4Servo.cpp` | Validates per-joint calibration records and unique PCA9685 channels, encodes/decodes versioned profiles with an FNV-1a checksum, and converts joint angles into PCA9685 tick frames (`makeFrame`) within the 198–499 count bench range. |
| Hardware & NVS | `include/R4Hardware.h`, `src/R4Hardware.cpp` | Drives the PCA9685 at `0x40` over I²C (GPIO 21 SDA, GPIO 22 SCL, 27,750,400 Hz oscillator, prescale 135, atomic 65-byte frame writes) and loads/saves the calibration profile in ESP32 NVS (`Preferences` namespace `"r4-motion"`). |

## USB serial commands

Connect at **115200 baud** with **Newline** line endings.

| Command | Mode | Effect |
|---|---|---|
| `HELP` | Any | Print the command summary. |
| `STATUS` | Any | Print PCA bus state, profile/gallop/dance/jump/level/recovery readiness, drive/edit flags, gamepad inputs (including `R1`), motion stage, active/selected mode, IMU health, roll/pitch and effective height target. |
| `SHOW` | Any | Print all 12 joint calibration records (active profile, or draft while in `EDIT` mode). |
| `OFF` | Any | Switch all PCA9685 outputs off, disable driving, and discard unsaved edits. |
| `CANCEL` | Any | Same as `OFF`: switch outputs off and discard unsaved edits. |
| `DRIVE` | Idle | Enable gamepad driving once a valid profile is saved and covers the required workspace. |
| `RECOVER [AUTO\|BELLY\|OUT\|IN] [FL\|FR\|RL\|RR]` | Drive | Queue a specific recovery routine (or IMU auto-select) to run when `L2` is held. |
| `IMUZERO` | Stationary | Re-calibrate MPU6050 resting gyro bias over 0.5 s when stationary (`Off`, `Standing`, `Settling` or `TiltCutoff`); release and re-hold `L2` afterwards to re-arm. |
| `EDIT` | Idle | Stop driving, copy the active profile into a draft, and enter single-joint calibration mode. |
| `SELECT <FL\|FR\|RL\|RR> <YAW\|PITCH\|KNEE> <0..15>` | `EDIT` | Select a joint and PCA channel, immediately holding only that channel at 351 counts. |
| `JOG <+/-1..5>` | `EDIT` (selected) | Step the active channel by 1–5 counts within the 198–499 bench bounds. |
| `MARK ZERO` | `EDIT` (selected) | Record the current tick count as CAD zero (`0°`). |
| `MARK LOW <negative deg>` | `EDIT` (selected) | Record the current tick count and measured negative angle. |
| `MARK HIGH <positive deg>` | `EDIT` (selected) | Record the current tick count and measured positive angle. |
| `STORE` | `EDIT` (selected) | Validate the joint record, switch outputs off, and store it in the draft profile. |
| `SAVE` | `EDIT` (no selection) | Validate all 12 joints, write and read back the checksummed NVS profile, and run the workspace travel check. |

## Compiling

Compile without uploading using Arduino CLI:

```powershell
arduino-cli compile --fqbn esp32-bluepad32:esp32:esp32 firmware/R4_Arduino
```

For full pairing, calibration, and driving steps, see [docs/commissioning.md](../../docs/commissioning.md).
