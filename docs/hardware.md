# R4 hardware summary

## Electronics

| Item | Specification |
|---|---|
| Microcontroller | Original ESP32 Dev Module |
| Gamepad interface | DualShock 4 over Bluetooth via **ESP32 + Bluepad32** board package (v4.1.0, FQBN `esp32-bluepad32:esp32:esp32`) |
| Servo driver | 16-channel PCA9685 breakout at I²C address `0x40` |
| I²C pins | GPIO 21 (SDA), GPIO 22 (SCL) |
| PCA9685 timing | Measured internal oscillator 27,750,400 Hz, prescale 135 (~49.82 Hz); 351 counts (~1,720 µs) centre; 198–499 count bench range |
| Actuators | 12 × MG996R servos (yaw, hip pitch, and direct-drive knee per leg) |
| Power | Separate servo supply and ESP32 logic supply with a common ground (do not power servos from the ESP32 board) |
| IMU | MPU6050 at I²C address 0x68 (shared GPIO 21/22 bus), mounted flat in body-frame alignment (+X forward, +Y left, +Z up); used by `level` mode, crawl/gallop gyro yaw-heading assist, recovery selection and `>55°` tilt cut-off in R4 firmware (see [MPU6050 Visualizer](../tools/MPU6050_Visualizer/README.md) for standalone bench checks) |

All twelve joints on the assembled robot have been commissioned and saved to ESP32 NVS; the measured channel map, zero counts, and endpoints are recorded in [r4_servo_calibration.json](r4_servo_calibration.json).

## Mechanical layout

- **Configuration**: four identical 3-DOF direct-drive legs mounted at the corners of an open carrying tray (X layout).
- **Link geometry**: 130 mm upper link (pitch to knee), 130 mm lower link (knee to foot centre), pitch pivot 65 mm outward and 42 mm below the yaw axis.
- **Structure**: 3D-printed in PETG with 95A TPU stretch-on grip socks on the feet.
- **Estimated dry mass**: 1.985 kg (from the CAD/simulation model).

## Parts and fasteners

| Item | Count | Use |
|---|---:|---|
| Chassis | 1 | Open carrying tray with four integral yaw mounts |
| Hip, upper and lower | 4 each | Same parts at each corner |
| MG996R, metal horn, 8 × 22 × 7 bearing | 12 each | Direct drive with integral Ø8.05 journal |
| M3 × 10 mm button-head screw | 48 | Two opposing servo flange eyes and two horn holes per motor |
| M3 hex nut, 5.5 mm across flats | 48 | One per M3 screw |
| Supplied spline-centre screw | 12 | Servo spline retention |
