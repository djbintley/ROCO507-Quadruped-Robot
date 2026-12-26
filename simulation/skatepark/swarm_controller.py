"""Vectorized NumPy swarm controller for N R4 quadrupeds wandering a skatepark."""

from __future__ import annotations

import math
import mujoco
import numpy as np

# Exact R4 kinematics matching simulation/routines.py
# Order matches robot body names: FL, RL, RR, FR
LEG_ORDER = ('FL', 'RL', 'RR', 'FR')
MOUNT_RAD = np.deg2rad([45.0, 135.0, -135.0, -45.0])  # FL, RL, RR, FR
RADIAL = np.column_stack([np.cos(MOUNT_RAD), np.sin(MOUNT_RAD)])
HIPS = 0.102256356 * RADIAL  # (4, 2)
LINK_L = 0.130
HIP_OFFSET = 0.065
HIP_DROP = 0.042
STAND_POSE = np.deg2rad([0.0, -27.0, 45.0])  # (3,)
STAND_Q12 = np.tile(STAND_POSE, 4)

# Gait phase offsets ordered (FL, RL, RR, FR)
OFFSETS_CRAWL = np.array([0.0, 0.75, 0.25, 0.50], dtype=np.float64)
OFFSETS_TROT = np.array([0.0, 0.50, 0.0, 0.50], dtype=np.float64)


def _compute_stand_feet() -> np.ndarray:
  yaw, p, k = STAND_POSE
  radius = HIP_OFFSET - LINK_L * (math.sin(p) + math.sin(p + k))
  z = -HIP_DROP - LINK_L * (math.cos(p) + math.cos(p + k))
  return np.column_stack([
      HIPS[:, 0] + radius * np.cos(MOUNT_RAD + yaw),
      HIPS[:, 1] + radius * np.sin(MOUNT_RAD + yaw),
      np.full(4, z),
  ])


STAND_FEET = _compute_stand_feet()  # (4, 3)


def _solve_single_ik(feet: np.ndarray) -> np.ndarray:
  """Solve R4 outward-bending IK for feet of shape (4, 3) -> (12,)."""
  xy = feet[:, :2] - HIPS
  yaw = np.arctan2(xy[:, 1], xy[:, 0]) - MOUNT_RAD
  yaw = (yaw + math.pi) % (2.0 * math.pi) - math.pi
  reach = np.linalg.norm(xy, axis=1) - HIP_OFFSET
  down = -feet[:, 2] - HIP_DROP
  cos_arg = np.clip((reach * reach + down * down) / (2.0 * LINK_L * LINK_L) - 1.0, -1.0, 1.0)
  knee = np.minimum(math.pi * 0.5, np.arccos(cos_arg))
  pitch = np.arctan2(-reach, down) - knee * 0.5
  return np.stack([yaw, pitch, knee], axis=1).reshape(12)


# 3-leg braced pose (shifts CoM over FR/RL/RR while FL waves!)
_BRACE_FEET = STAND_FEET.copy()
_BRACE_FEET[:, :2] += np.array([0.026, 0.026])
BRACE_Q12 = _solve_single_ik(_BRACE_FEET)
WAVE_LIFT_Q3 = np.deg2rad([0.0, -72.0, 85.0])  # high friendly paw wave for FL leg

STATE_WALK = 0
STATE_PAUSE = 1
STATE_WAVE = 3

WAVE_DURATION = 3.80


def _smoothstep(u: float) -> float:
  u = max(0.0, min(1.0, u))
  return u * u * (3.0 - 2.0 * u)


class SwarmController:
  """Autonomous wandering, heading commitment, avoidance, and waving for N R4s."""

  def __init__(self, n_robots: int, park_layout, seed: int = 42) -> None:
    self.n = n_robots
    self.park = park_layout
    self.seed = seed
    self.rng = np.random.default_rng(seed)

    # Tunable live parameters
    self.gait_mode: str = 'trot'  # 'trot', 'mixed', 'crawl'
    self.speed_scale: float = 1.0
    self.avoidance: bool = True
    self.auto_recover: bool = True
    self.control_dt: float = 0.02

    # Cached MuJoCo indices (populated in bind)
    self.tray_ids = np.zeros(n_robots, dtype=np.int32)
    self.free_qpos_idx = np.zeros((n_robots, 7), dtype=np.int32)
    self.free_qvel_idx = np.zeros((n_robots, 6), dtype=np.int32)
    self.joint_qpos_idx = np.zeros((n_robots, 12), dtype=np.int32)
    self.act_idx = np.zeros((n_robots, 12), dtype=np.int32)
    self.jnt_lo = np.zeros(12, dtype=np.float64)
    self.jnt_hi = np.zeros(12, dtype=np.float64)

    # Per-robot behavioral state
    self.phases = np.zeros(n_robots, dtype=np.float64)
    self.cadence = np.ones(n_robots, dtype=np.float64)
    self.is_crawl = np.zeros(n_robots, dtype=bool)
    self.state = np.full(n_robots, STATE_WALK, dtype=np.int32)
    self.state_timer = np.zeros(n_robots, dtype=np.float64)
    self.wave_cooldown = np.zeros(n_robots, dtype=np.float64)
    self.wave_start_q = np.zeros((n_robots, 12), dtype=np.float64)
    self.cmd = np.zeros((n_robots, 3), dtype=np.float64)  # (fwd, strafe, turn)
    self.waypoints = np.zeros((n_robots, 2), dtype=np.float64)
    self.last_progress_xy = np.zeros((n_robots, 2), dtype=np.float64)
    self.stuck_timer = np.zeros(n_robots, dtype=np.float64)
    self.tip_timer = np.zeros(n_robots, dtype=np.float64)
    self.step_counter = 0

    # Telemetry snapshot
    self.upright_count = n_robots
    self.walking_count = n_robots
    self.waving_count = 0
    self.avg_speed = 0.0

  def bind(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """Cache flat index arrays for fast vectorized access."""
    for i in range(self.n):
      p = f'r{i:02d}_'
      self.tray_ids[i] = model.body(f'{p}tray').id
      fj = model.joint(f'{p}free')
      qa = int(fj.qposadr[0])
      va = int(fj.dofadr[0])
      self.free_qpos_idx[i] = np.arange(qa, qa + 7, dtype=np.int32)
      self.free_qvel_idx[i] = np.arange(va, va + 6, dtype=np.int32)
      k = 0
      for leg in LEG_ORDER:
        for part in ('Hip', 'Upper', 'Lower'):
          jn = f'{p}{leg}_{part}'
          j = model.joint(jn)
          self.joint_qpos_idx[i, k] = int(j.qposadr[0])
          self.act_idx[i, k] = int(model.actuator(f'{jn}_pos').id)
          if i == 0:
            self.jnt_lo[k] = float(j.range[0])
            self.jnt_hi[k] = float(j.range[1])
          k += 1
    self.reset_state(data)

  def reset_state(self, data: mujoco.MjData) -> None:
    """Randomize gait phases, cadences, staggered wave timers, and far waypoints."""
    self.rng = np.random.default_rng(self.seed + 7)
    self.phases = self.rng.uniform(0.0, 1.0, size=self.n)
    self.cadence = self.rng.uniform(0.90, 1.10, size=self.n)
    self.is_crawl = self.rng.random(self.n) < 0.15  # 85% trot / 15% crawl in 'mixed'
    self.state.fill(STATE_WALK)
    self.state_timer.fill(0.0)
    self.wave_cooldown = self.rng.uniform(3.0, 13.0, size=self.n)
    self.wave_start_q[:] = STAND_Q12[None, :]
    self.cmd.fill(0.0)
    self.stuck_timer.fill(0.0)
    self.tip_timer.fill(0.0)
    self.step_counter = 0

    for i in range(self.n):
      xy_i = data.qpos[self.free_qpos_idx[i, :2]]
      self.waypoints[i] = self.park.sample_far_waypoint(xy_i, self.rng, min_dist=4.0)
      self.last_progress_xy[i] = xy_i

  def trigger_wave_all(self, data: mujoco.MjData | None = None) -> None:
    """Start a synchronized friendly wave on all upright robots."""
    for i in range(self.n):
      self.state[i] = STATE_WAVE
      self.state_timer[i] = 0.0
      self.wave_cooldown[i] = float(self.rng.uniform(11.0, 22.0))
      if data is not None:
        self.wave_start_q[i] = data.qpos[self.joint_qpos_idx[i]].copy()
      else:
        self.wave_start_q[i] = STAND_Q12.copy()

  def _vectorized_foot_trajectory(self, f: np.ndarray, stance: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    f = f % 1.0
    in_stance = f < stance
    stride = np.where(in_stance, 0.5 - f / stance, 0.0)
    swing = np.clip((f - stance) / np.maximum(1.0 - stance, 1e-4), 0.0, 1.0)
    smooth = swing * swing * (3.0 - 2.0 * swing)
    stride = np.where(in_stance, stride, -0.5 + smooth)
    lift = np.where(in_stance, 0.0, np.sin(math.pi * swing) ** 2)
    return stride, lift

  def _vectorized_ik(self, feet: np.ndarray) -> np.ndarray:
    xy = feet[:, :, :2] - HIPS[None, :, :]
    yaw = np.arctan2(xy[:, :, 1], xy[:, :, 0]) - MOUNT_RAD[None, :]
    yaw = (yaw + math.pi) % (2.0 * math.pi) - math.pi
    reach = np.linalg.norm(xy, axis=2) - HIP_OFFSET
    down = -feet[:, :, 2] - HIP_DROP
    cos_arg = np.clip((reach * reach + down * down) / (2.0 * LINK_L * LINK_L) - 1.0, -1.0, 1.0)
    knee = np.minimum(math.pi * 0.5, np.arccos(cos_arg))
    pitch = np.arctan2(-reach, down) - knee * 0.5
    return np.stack([yaw, pitch, knee], axis=2).reshape(self.n, 12)

  def _compute_gait_targets(
      self,
      use_crawl: np.ndarray,
      roll: np.ndarray,
      pitch: np.ndarray,
  ) -> np.ndarray:
    offsets = np.where(use_crawl[:, None], OFFSETS_CRAWL[None, :], OFFSETS_TROT[None, :])
    stance = np.where(use_crawl[:, None], 0.78, 0.60)
    stride_amp = np.where(use_crawl[:, None], 0.062, 0.085)
    lift_amp = np.where(use_crawl[:, None], 0.034, 0.042)

    f = (self.phases[:, None] + offsets) % 1.0
    stride, lift = self._vectorized_foot_trajectory(f, stance)

    feet = np.broadcast_to(STAND_FEET[None, :, :], (self.n, 4, 3)).copy()
    mag = np.clip(np.linalg.norm(self.cmd, axis=1), 0.0, 1.0)

    rot_xy = np.stack([-STAND_FEET[:, 1], STAND_FEET[:, 0]], axis=1) / 0.16
    cmd_xy = self.cmd[:, None, :2] + 0.68 * self.cmd[:, None, 2:3] * rot_xy[None, :, :]
    feet[:, :, :2] += stride_amp[:, :, None] * cmd_xy * stride[:, :, None]
    feet[:, :, 2] += lift_amp * mag[:, None] * lift

    if np.any(use_crawl):
      shift_w = np.exp(-0.5 * (((f - 0.88 + 0.5) % 1.0 - 0.5) / 0.118) ** 2) * mag[:, None]
      shift = (0.014 * shift_w[:, :, None] * RADIAL[None, :, :]).sum(axis=1)
      feet[:, :, :2] += np.where(use_crawl[:, None, None], shift[:, None, :], 0.0)

    r_c = np.clip(roll, -0.35, 0.35)
    p_c = np.clip(pitch, -0.35, 0.35)
    dz = np.clip(0.18 * (np.tan(r_c)[:, None] * feet[:, :, 1] - np.tan(p_c)[:, None] * feet[:, :, 0]), -0.018, 0.018)
    feet[:, :, 2] += dz

    return self._vectorized_ik(feet)

  def _wave_pose(self, i: int, t: float) -> np.ndarray:
    """Smooth 3-leg-braced front-left paw wave matching simulation/routines.py."""
    if t < 0.55:
      s = _smoothstep(t / 0.55)
      return self.wave_start_q[i] + s * (BRACE_Q12 - self.wave_start_q[i])
    if t < 0.95:
      s = _smoothstep((t - 0.55) / 0.40)
      pose = BRACE_Q12.copy()
      pose[0:3] = BRACE_Q12[0:3] + s * (WAVE_LIFT_Q3 - BRACE_Q12[0:3])
      return pose
    if t < 3.05:
      pose = BRACE_Q12.copy()
      pose[0:3] = WAVE_LIFT_Q3
      pose[0] = 0.49 * math.sin(2.0 * math.pi * 1.4 * (t - 0.95))
      return pose
    if t < 3.40:
      s = _smoothstep((t - 3.05) / 0.35)
      pose = BRACE_Q12.copy()
      pose[0:3] = WAVE_LIFT_Q3 + s * (BRACE_Q12[0:3] - WAVE_LIFT_Q3)
      return pose
    s = _smoothstep((t - 3.40) / 0.40)
    return BRACE_Q12 + s * (STAND_Q12 - BRACE_Q12)

  def maybe_step(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    stride_steps = max(1, round(self.control_dt / model.opt.timestep))
    if self.step_counter % stride_steps == 0:
      self._update(data, stride_steps * model.opt.timestep)
    self.step_counter += 1

  def _update(self, data: mujoco.MjData, dt: float) -> None:
    pos = data.xpos[self.tray_ids]
    xy = pos[:, :2]
    rmat = data.xmat[self.tray_ids].reshape(self.n, 3, 3)
    fwd_w = rmat[:, :2, 0]
    left_w = rmat[:, :2, 1]
    up_z = np.clip(rmat[:, 2, 2], -1.0, 1.0)
    tilt = np.arccos(up_z)

    roll = np.arctan2(rmat[:, 2, 1], rmat[:, 2, 2])
    pitch = np.arctan2(-rmat[:, 2, 0], np.hypot(rmat[:, 2, 1], rmat[:, 2, 2]))

    vel_xy = data.qvel[self.free_qvel_idx[:, :2]]
    speeds = np.linalg.norm(vel_xy, axis=1)
    self.upright_count = int(np.sum(tilt < math.radians(38.0)))
    self.walking_count = int(np.sum(self.state == STATE_WALK))
    self.waving_count = int(np.sum(self.state == STATE_WAVE))
    self.avg_speed = float(np.mean(speeds))

    # Tip detection & auto-righting
    tipped = tilt > math.radians(64.0)
    self.tip_timer = np.where(tipped, self.tip_timer + dt, 0.0)
    if self.auto_recover:
      need_reset = self.tip_timer > 2.2
      if np.any(need_reset):
        for i in np.flatnonzero(need_reset):
          yaw = float(math.atan2(fwd_w[i, 1], fwd_w[i, 0]))
          sx, sy = float(xy[i, 0]), float(xy[i, 1])
          sz = self.park.surface_height(sx, sy) + 0.310
          qa = self.free_qpos_idx[i]
          va = self.free_qvel_idx[i]
          data.qpos[qa[0:3]] = [sx, sy, sz]
          data.qpos[qa[3:7]] = [math.cos(yaw * 0.5), 0.0, 0.0, math.sin(yaw * 0.5)]
          data.qvel[va] = 0.0
          data.qpos[self.joint_qpos_idx[i]] = STAND_Q12
          self.tip_timer[i] = 0.0
          self.state[i] = STATE_WALK
          self.waypoints[i] = self.park.sample_far_waypoint(xy[i], self.rng, min_dist=4.0)

    # Periodic waving cooldown
    walking = self.state == STATE_WALK
    self.wave_cooldown = np.where(walking, self.wave_cooldown - dt, self.wave_cooldown)
    start_wave = walking & (self.wave_cooldown <= 0.0) & (tilt < math.radians(14.0))
    if np.any(start_wave):
      for i in np.flatnonzero(start_wave):
        self.state[i] = STATE_WAVE
        self.state_timer[i] = 0.0
        self.wave_cooldown[i] = float(self.rng.uniform(11.0, 22.0))
        self.wave_start_q[i] = data.qpos[self.joint_qpos_idx[i]].copy()

    # Advance active wave timers
    waving = self.state == STATE_WAVE
    self.state_timer = np.where(waving, self.state_timer + dt, self.state_timer)
    end_wave = waving & (self.state_timer >= WAVE_DURATION)
    if np.any(end_wave):
      for i in np.flatnonzero(end_wave):
        self.state[i] = STATE_WALK
        self.state_timer[i] = 0.0
        self.last_progress_xy[i] = xy[i]
        self.stuck_timer[i] = 0.0

    # Steering vector toward waypoints
    to_wp = self.waypoints - xy
    dist_wp = np.linalg.norm(to_wp, axis=1)
    dir_w = to_wp / np.maximum(dist_wp[:, None], 1e-4)

    # Reached waypoint -> pick a new FAR waypoint so robots keep cruising across the park
    arrived = (dist_wp < 0.55) & (self.state == STATE_WALK)
    if np.any(arrived):
      for i in np.flatnonzero(arrived):
        self.waypoints[i] = self.park.sample_far_waypoint(xy[i], self.rng, min_dist=4.0)
        self.last_progress_xy[i] = xy[i]
        self.stuck_timer[i] = 0.0

    # Repulsion vector & immediate deadlock escape (no stalling in front of walls!)
    rep = self.park.obstacle_repulsion(xy)
    rep_norm = np.linalg.norm(rep, axis=1)
    rep_dot = np.sum(rep * dir_w, axis=1) / np.maximum(rep_norm, 1e-4)
    blocked = (self.state == STATE_WALK) & (rep_norm > 0.35) & (rep_dot < -0.55)
    if np.any(blocked):
      for i in np.flatnonzero(blocked):
        self.waypoints[i] = self.park.sample_far_waypoint(xy[i], self.rng, min_dist=3.8, prefer_dir=rep[i])
        self.last_progress_xy[i] = xy[i]
        self.stuck_timer[i] = 0.0
      to_wp = self.waypoints - xy
      dist_wp = np.linalg.norm(to_wp, axis=1)
      dir_w = to_wp / np.maximum(dist_wp[:, None], 1e-4)

    # Progress / stuck detection (generous 7.0s window so robots hold heading)
    prog = np.linalg.norm(xy - self.last_progress_xy, axis=1)
    walking = self.state == STATE_WALK
    self.stuck_timer = np.where(walking & (prog < 0.20), self.stuck_timer + dt, 0.0)
    self.last_progress_xy = np.where((prog >= 0.20)[:, None], xy, self.last_progress_xy)
    stuck = walking & (self.stuck_timer > 7.0)
    if np.any(stuck):
      for i in np.flatnonzero(stuck):
        self.waypoints[i] = self.park.sample_far_waypoint(xy[i], self.rng, min_dist=4.0)
        self.last_progress_xy[i] = xy[i]
        self.stuck_timer[i] = 0.0

    steer = dir_w + rep
    if self.avoidance and self.n > 1:
      diff = xy[:, None, :] - xy[None, :, :]
      d2 = np.sum(diff * diff, axis=2)
      np.fill_diagonal(d2, 999.0)
      d = np.sqrt(d2)
      r_sep = 0.60
      mask = d < r_sep
      w = np.where(mask, (r_sep - d) / (r_sep * np.maximum(d, 0.08)), 0.0)
      sep = np.sum(diff * w[:, :, None], axis=1)
      steer += 0.95 * sep

    steer_norm = np.linalg.norm(steer, axis=1)
    steer_u = steer / np.maximum(steer_norm[:, None], 1e-4)

    # Turn-then-Cruise steering: pivot cleanly when far off-heading, otherwise drive straight!
    fwd_dot = np.sum(steer_u * fwd_w, axis=1)
    left_dot = np.sum(steer_u * left_w, axis=1)
    heading_err = np.arctan2(left_dot, fwd_dot)
    turning = np.abs(heading_err) > math.radians(38.0)

    des_fwd = np.where(turning, 0.12, 1.0)
    des_turn = np.where(
        turning,
        np.clip(heading_err * 1.40, -1.0, 1.0),
        np.clip(heading_err * 0.75, -0.55, 0.55),
    )
    des_strafe = np.zeros(self.n, dtype=np.float64)

    des_cmd = np.stack([des_fwd, des_strafe, des_turn], axis=1)
    des_cmd *= (self.state == STATE_WALK)[:, None]
    des_cmd *= float(np.clip(self.speed_scale, 0.25, 1.8))

    alpha = min(1.0, dt * 5.0)
    self.cmd += alpha * (des_cmd - self.cmd)

    if self.gait_mode == 'trot':
      use_crawl = np.zeros(self.n, dtype=bool)
    elif self.gait_mode == 'crawl':
      use_crawl = np.ones(self.n, dtype=bool)
    else:
      use_crawl = self.is_crawl

    periods = np.where(use_crawl, 1.25, 0.62) / self.cadence
    spd_fac = np.clip(self.speed_scale, 0.35, 1.65)
    moving = (self.state == STATE_WALK) & (np.linalg.norm(self.cmd, axis=1) > 0.05)
    self.phases = (self.phases + np.where(moving, dt * spd_fac / periods, 0.0)) % 1.0

    targets = self._compute_gait_targets(use_crawl, roll, pitch)

    # Override targets for robots currently performing the 3-leg-braced wave
    waving = self.state == STATE_WAVE
    if np.any(waving):
      for i in np.flatnonzero(waving):
        targets[i] = self._wave_pose(i, float(self.state_timer[i]))

    targets = np.clip(targets, self.jnt_lo[None, :], self.jnt_hi[None, :])
    data.ctrl[self.act_idx] = targets
