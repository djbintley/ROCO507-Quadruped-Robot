"""Complementary roll/pitch estimation and bounded body-level correction.

The MuJoCo sensor is ideal and aligned with the body. This is a simulation
controller, not a calibrated MPU6050 driver for the physical robot.
"""
import math

GRAVITY = 9.81
FILTER_TIME_CONSTANT = 0.5  # seconds, like the firmware's initial setting
MAX_TILT = math.radians(25)  # bound on correction, not a physical joint limit
LEVEL_GAIN = 0.4  # Conservative simulation-only tuning.
INTEGRAL_GAIN = 0.5  # Per second; simulation-only tuning.
MAX_INTEGRAL_SLOPE = 0.4  # Bound accumulated correction to limit windup.
MAX_HEIGHT_CORRECTION = 0.05  # metres


class AttitudeEstimator:
    """Fuse body-frame specific acceleration (m/s²) and gyro (rad/s)."""
    def __init__(self):
        self.roll = 0.0
        self.pitch = 0.0
        self.initialized = False

    def update(self, acceleration, gyro, dt):
        ax, ay, az = acceleration
        magnitude = math.sqrt(ax * ax + ay * ay + az * az)
        # Linear acceleration corrupts gravity estimates. Ignore obviously
        # non-gravitational or invalid samples, retaining gyro prediction.
        valid_accel = (0.8 * GRAVITY <= magnitude <= 1.2 * GRAVITY and
                       all(math.isfinite(v) for v in (ax, ay, az)))
        if valid_accel:
            acc_roll = math.atan2(ay, az)
            acc_pitch = math.atan2(-ax, math.hypot(ay, az))
            if not self.initialized:
                self.roll, self.pitch = acc_roll, acc_pitch
                self.initialized = True
                return self.roll, self.pitch
        gx, gy, gz = gyro
        if all(math.isfinite(v) for v in gyro):
            # Convert body angular rates to Euler rates. Bound the pitch used
            # in tan/cos so a fall cannot cause a division by zero.
            pitch = max(-1.4, min(1.4, self.pitch))
            roll_rate = gx + math.sin(self.roll) * math.tan(pitch) * gy + math.cos(self.roll) * math.tan(pitch) * gz
            pitch_rate = math.cos(self.roll) * gy - math.sin(self.roll) * gz
            self.roll += roll_rate * dt
            self.pitch += pitch_rate * dt
        if valid_accel:
            alpha = FILTER_TIME_CONSTANT / (FILTER_TIME_CONSTANT + dt)
            # Samples near inversion can alternate between +pi and -pi.
            # Follow the shorter arc between them so gravity still points down.
            self.roll += (1 - alpha) * math.remainder(acc_roll - self.roll, 2 * math.pi)
            self.pitch = alpha * self.pitch + (1 - alpha) * acc_pitch
            self.initialized = True
        self.roll = math.remainder(self.roll, 2 * math.pi)
        return self.roll, self.pitch


class LevelController:
    """Accumulate sustained tilt to reduce steady errors on a slope."""
    def __init__(self):
        self.roll_integral = 0.0
        self.pitch_integral = 0.0

    def reset(self):
        self.roll_integral = 0.0
        self.pitch_integral = 0.0

    def update(self, roll, pitch, dt, yaw_rate=0.0):
        # Express the accumulated correction in the rotating body frame,
        # using the simulated gyro rather than world orientation.
        turn = yaw_rate * dt if math.isfinite(yaw_rate) else 0.0
        cosine, sine = math.cos(turn), math.sin(turn)
        previous_roll, previous_pitch = self.roll_integral, self.pitch_integral
        self.roll_integral = cosine * previous_roll + sine * previous_pitch
        self.pitch_integral = -sine * previous_roll + cosine * previous_pitch
        roll = max(-MAX_TILT, min(MAX_TILT, roll))
        pitch = max(-MAX_TILT, min(MAX_TILT, pitch))
        self.roll_integral = max(-MAX_INTEGRAL_SLOPE, min(MAX_INTEGRAL_SLOPE,
            self.roll_integral + INTEGRAL_GAIN * math.tan(roll) * dt))
        self.pitch_integral = max(-MAX_INTEGRAL_SLOPE, min(MAX_INTEGRAL_SLOPE,
            self.pitch_integral + INTEGRAL_GAIN * math.tan(pitch) * dt))
        return self.roll_integral, self.pitch_integral


def foot_height_correction(roll, pitch, foot_x, foot_y, integral=(0.0, 0.0)):
    """Raise the target under the high side so the body settles toward level."""
    roll = max(-MAX_TILT, min(MAX_TILT, roll))
    pitch = max(-MAX_TILT, min(MAX_TILT, pitch))
    roll_slope = LEVEL_GAIN * math.tan(roll) + integral[0]
    pitch_slope = LEVEL_GAIN * math.tan(pitch) + integral[1]
    correction = roll_slope * foot_y - pitch_slope * foot_x
    return max(-MAX_HEIGHT_CORRECTION, min(MAX_HEIGHT_CORRECTION, correction))
