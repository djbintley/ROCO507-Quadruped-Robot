"""Body-frame foot trajectories and inverse kinematics for the simulator.

Parameters are preliminary estimates. They are not calibrated servo commands.
"""
import math
from stabilization import foot_height_correction

UPPER_LENGTH = 0.15  # metres
LOWER_LENGTH = 0.15
HIP_OFFSET = 0.105  # metres, square body; estimated
FOOT_OUTREACH = 0.085  # metres from each hip in its mounting direction
FOOT_HEIGHT = -0.23  # metres relative to the hip
MIN_HEIGHT_OFFSET = -0.02  # metres from the default pose; simulation-only limits
MAX_HEIGHT_OFFSET = 0.02
HEIGHT_ADJUST_RATE = 0.02  # metres per second while a height key is held
STRIDE_LENGTH = 0.055  # metres per cycle at full input
STEP_HEIGHT = 0.025  # metres
HIP_MOUNTS = (math.pi / 4, -math.pi / 4, 3 * math.pi / 4, -3 * math.pi / 4)
HIP_POSITIONS = ((HIP_OFFSET, HIP_OFFSET), (HIP_OFFSET, -HIP_OFFSET),
                 (-HIP_OFFSET, HIP_OFFSET), (-HIP_OFFSET, -HIP_OFFSET))
# Phase offsets in front-left, front-right, rear-left, rear-right order.
GAITS = {
    "crawl": {"period": 1.3, "stance": 0.75, "offsets": (0.0, 0.5, 0.75, 0.25)},
    "trot": {"period": 0.7, "stance": 0.60, "offsets": (0.0, 0.5, 0.5, 0.0)},
}


def command_from_keys(keys):
    """Return normalized forward, left and counter-clockwise commands."""
    forward = int("W" in keys) - int("S" in keys)
    left = int("A" in keys) - int("D" in keys)
    turn = int("Q" in keys) - int("E" in keys)
    length = math.hypot(forward, left)
    if length:
        forward /= length
        left /= length
    return forward, left, turn


def height_command_from_keys(keys):
    """Return +1 to raise, -1 to lower, or 0 to hold the current height."""
    return int("LEFT_SHIFT" in keys) - int("LEFT_CONTROL" in keys)


def foot_trajectory(phase, stance_fraction):
    """Foot displacement along stride and upward lift, each in [0, 1]."""
    phase %= 1.0
    if phase < stance_fraction:
        return 0.5 - phase / stance_fraction, 0.0
    swing = (phase - stance_fraction) / (1.0 - stance_fraction)
    smooth = swing * swing * (3.0 - 2.0 * swing)
    return -0.5 + smooth, math.sin(math.pi * swing) ** 2


def leg_ik(x, y, z, mount_yaw):
    """Solve outward-bending yaw/hip/knee joints for a hip-relative target.

    Unreachable distances are projected to the closest reachable radius.
    Angles are in radians, in the simulator's joint convention.
    """
    yaw = math.atan2(y, x) - mount_yaw
    yaw = (yaw + math.pi) % (2 * math.pi) - math.pi
    horizontal = math.hypot(x, y)
    distance = math.hypot(horizontal, z)
    distance = max(abs(UPPER_LENGTH - LOWER_LENGTH) + 1e-6,
                   min(distance, UPPER_LENGTH + LOWER_LENGTH - 1e-6))
    knee = math.pi - math.acos(max(-1.0, min(1.0,
        (UPPER_LENGTH ** 2 + LOWER_LENGTH ** 2 - distance ** 2)
        / (2 * UPPER_LENGTH * LOWER_LENGTH))))
    shoulder_offset = math.acos(max(-1.0, min(1.0,
        (UPPER_LENGTH ** 2 + distance ** 2 - LOWER_LENGTH ** 2)
        / (2 * UPPER_LENGTH * distance))))
    upper = math.atan2(-horizontal, -z) - shoulder_offset
    return yaw, upper, knee


def gait_targets(phase, command, gait="crawl", attitude=(0.0, 0.0), height_offset=0.0,
                 level_integral=(0.0, 0.0)):
    """Return 12 joint targets from body-frame motion and a gait cycle phase."""
    forward, left, turn = command
    settings = GAITS[gait]
    activity = min(1.0, max(abs(forward), abs(left), abs(turn)))
    height_offset = max(MIN_HEIGHT_OFFSET, min(MAX_HEIGHT_OFFSET, height_offset))
    targets = []
    for (mount, (hip_x, hip_y), offset) in zip(
            HIP_MOUNTS, HIP_POSITIONS, settings["offsets"]):
        stride_phase, lift_phase = foot_trajectory(phase + offset, settings["stance"])
        # Combine translation with a tangential component for yaw rotation.
        stride_x = STRIDE_LENGTH * (forward - turn * hip_y / HIP_OFFSET * 0.5)
        stride_y = STRIDE_LENGTH * (left + turn * hip_x / HIP_OFFSET * 0.5)
        x = FOOT_OUTREACH * math.cos(mount) + stride_x * stride_phase
        y = FOOT_OUTREACH * math.sin(mount) + stride_y * stride_phase
        foot_x, foot_y = hip_x + x, hip_y + y
        correction = foot_height_correction(*attitude, foot_x, foot_y, level_integral)
        z = FOOT_HEIGHT - height_offset + STEP_HEIGHT * activity * lift_phase + correction
        yaw, upper, knee = leg_ik(x, y, z, mount)
        # Explicitly match the provisional limits in robot.xml, including when
        # leveling and a swing step together request an unreachable pose.
        targets.extend((max(-1.5, min(1.5, yaw)),
                        max(-2.0, min(2.0, upper)),
                        max(0.0, min(math.pi / 2, knee))))
    return targets


class GaitController:
    """Advance the gait and smoothly ramp joystick-like keyboard commands."""
    def __init__(self):
        self.phase = 0.0
        self.command = [0.0, 0.0, 0.0]
        self.gait = "crawl"
        self.height_offset = 0.0

    def update(self, desired, dt, attitude=(0.0, 0.0), height_command=0, level_integral=(0.0, 0.0)):
        height_command = max(-1, min(1, height_command))
        self.height_offset = max(MIN_HEIGHT_OFFSET, min(MAX_HEIGHT_OFFSET,
            self.height_offset + HEIGHT_ADJUST_RATE * height_command * dt))
        rate = min(1.0, dt * 3.0)
        for index in range(3):
            self.command[index] += (desired[index] - self.command[index]) * rate
            if abs(self.command[index]) < 0.001 and desired[index] == 0:
                self.command[index] = 0.0
        if any(self.command):
            self.phase = (self.phase + dt / GAITS[self.gait]["period"]) % 1.0
        return gait_targets(self.phase, self.command, self.gait, attitude, self.height_offset, level_integral)
