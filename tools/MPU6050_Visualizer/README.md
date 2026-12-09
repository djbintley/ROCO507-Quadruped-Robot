# MPU6050 visual check

This standalone sketch streams raw MPU6050 measurements over USB serial. The browser viewer turns those measurements into a live 3D sensor-frame display and shows the accelerometer, gyroscope, and temperature values.

The current R4 quadruped firmware does not read the MPU6050; this tool is a standalone bench diagnostic for verifying sensor wiring and raw IMU output.

## Before connecting

On the R4 wiring, I²C uses **GPIO 21 (SDA)** and **GPIO 22 (SCL)**. In `MPU6050_Visualizer.ino`, set `MPU6050_SDA_PIN` and `MPU6050_SCL_PIN` to match your wiring (leaving both at `-1` uses the selected ESP32 board's default I²C pins, which are also GPIO 21/22 on a standard ESP32 Dev Module). The sketch checks both common MPU6050 addresses (`0x68` and `0x69`).

Use the correct logic voltage for the breakout and share ground between the ESP32 and sensor. Keep the servo supply disconnected during this bench check.

## Run it

1. Open this folder as an Arduino sketch and compile/upload `MPU6050_Visualizer.ino` for the board in use (for the standard ESP32 Dev Module, `esp32:esp32:esp32`).
2. Connect the board to the computer with USB.
3. Double-click `Start_Visualizer.bat` (or run `python run_visualizer.py`). A browser page opens; keep the small server window open while using the viewer.
4. In Microsoft Edge or Google Chrome, choose **Connect USB** and select the ESP32 serial port. The viewer uses 115200 baud.
5. Place the sensor still and level, choose **Calibrate level & gyro**, and keep it still until calibration completes. Then tilt and rotate it by hand.

Uploading this standalone sketch replaces the firmware currently on the ESP32 until the R4 quadruped sketch is uploaded again. This diagnostic sketch does not command the robot's servos.

The orientation uses a complementary filter: gravity helps stabilize roll and pitch, while the gyro tracks quick changes. Yaw is gyro-only and will drift because this board has no compass. Relative position is a double integration of acceleration and will drift quickly; it is an illustration of short movements, not a reliable location measurement. Press **Reset position** to clear its trail and relative displacement.

The displayed axes follow the MPU6050 module's own X/Y/Z directions rather than a transformed quadruped body frame.

If the page reports `MPU6050_NOT_FOUND`, check the configured SDA/SCL pins, connections, sensor power, and address strap.
