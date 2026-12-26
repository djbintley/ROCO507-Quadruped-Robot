"""Simulation-side Studio plugin for the R4 photorealistic-ish skatepark."""

from __future__ import annotations

import math
import pathlib
import sys
import time

_HERE = pathlib.Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
  sys.path.insert(0, str(_HERE))

import messages as user_messages
import mujoco
from mujoco.studio import messages
from mujoco.studio import plugin
import numpy as np
import park_builder
import pbr_textures
import r4_factory
import swarm_controller

ASSETS_DIR = _HERE / 'assets'
TEX_DIR = ASSETS_DIR / 'textures'
MESH_DIR = ASSETS_DIR / 'meshes'
SCENE_XML = _HERE / 'scene.xml'


def build_skatepark_spec(
    robot_count: int = 10,
    seed: int = 42,
) -> tuple[mujoco.MjSpec, park_builder.SkateparkLayout, list[tuple[float, float, float, float]]]:
  """Build the complete MjSpec scene with PBR skatepark and N R4 quadrupeds."""
  spec = mujoco.MjSpec()
  spec.modelname = 'r4_skatepark_swarm'
  spec.compiler.degree = False
  spec.compiler.meshdir = str(MESH_DIR)
  spec.compiler.texturedir = str(TEX_DIR)
  spec.compiler.autolimits = True

  # Fast stable physics options
  spec.option.timestep = 0.004
  spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
  spec.option.cone = mujoco.mjtCone.mjCONE_PYRAMIDAL
  spec.option.iterations = 25
  spec.option.ls_iterations = 8

  pbr_textures.register_pbr_materials(spec, TEX_DIR)
  layout = park_builder.build_skatepark(spec, MESH_DIR)
  r4_factory.register_r4_assets(spec, MESH_DIR)

  rng = np.random.default_rng(seed)
  spawns = layout.sample_spawn_poses(robot_count, rng)
  for i, (x, y, z_surf, yaw) in enumerate(spawns):
    r4_factory.add_r4_robot(spec, i, (x, y, z_surf + 0.310), yaw, i)

  return spec, layout, spawns


class SimPlugin(plugin.SimPlugin):
  """Builds the R4 skatepark scene and drives the vectorized swarm controller."""

  robot_count: int = 10
  seed: int = 42
  gait_mode: str = 'trot'
  speed_scale: float = 1.0
  avoidance: bool = True
  auto_recover: bool = True

  spec: mujoco.MjSpec | None = None
  layout: park_builder.SkateparkLayout | None = None
  controller: swarm_controller.SwarmController | None = None
  reset_requested: bool = False
  _last_step_t: float = 0.0
  _step_ms_ema: float = 1.0
  _last_telemetry_t: float = 0.0

  def _apply_live_params(self) -> None:
    if self.controller is not None:
      self.controller.gait_mode = self.gait_mode
      self.controller.speed_scale = self.speed_scale
      self.controller.avoidance = self.avoidance
      self.controller.auto_recover = self.auto_recover

  def _scatter_robots(self, model: mujoco.MjModel, data: mujoco.MjData, seed: int) -> None:
    if self.layout is None or self.controller is None:
      return
    rng = np.random.default_rng(seed)
    spawns = self.layout.sample_spawn_poses(self.robot_count, rng)
    mujoco.mj_resetData(model, data)
    stand = swarm_controller.STAND_Q12
    for i, (x, y, z_surf, yaw) in enumerate(spawns):
      qa = self.controller.free_qpos_idx[i]
      data.qpos[qa[0:3]] = [x, y, z_surf + 0.310]
      data.qpos[qa[3:7]] = [math.cos(yaw * 0.5), 0.0, 0.0, math.sin(yaw * 0.5)]
      data.qpos[self.controller.joint_qpos_idx[i]] = stand
      data.ctrl[self.controller.act_idx[i]] = stand
    mujoco.mj_forward(model, data)
    self.controller.seed = seed
    self.controller.reset_state(data)
    self._apply_live_params()

  @messages.handler
  def on_load_model(self, event: messages.LoadModelEvent) -> bool:
    if event.path:
      return False
    spec, layout, _ = build_skatepark_spec(self.robot_count, self.seed)
    self.spec = spec
    self.layout = layout
    self.handle.set_model(spec)
    return True

  @messages.handler
  def on_post_model(self, event: messages.PostModelEvent) -> None:
    if self.layout is None:
      self.layout = park_builder.SkateparkLayout()
    self.controller = swarm_controller.SwarmController(self.robot_count, self.layout, self.seed)
    self.controller.bind(event.model, event.data)
    self._apply_live_params()
    if self.reset_requested or event.data.time < 1e-6:
      self.reset_requested = False
      self._scatter_robots(event.model, event.data, self.seed)
    self._last_step_t = time.perf_counter()
    self._last_telemetry_t = 0.0

  @messages.handler
  def on_reset(self, event: messages.ResetEvent) -> None:
    del event
    if self.handle.model is not None and self.handle.data is not None:
      self.seed += 1
      self._scatter_robots(self.handle.model, self.handle.data, self.seed)

  @messages.handler
  def on_wave_all(self, event: user_messages.WaveAllEvent) -> None:
    del event
    if self.controller is not None:
      self.controller.trigger_wave_all(self.handle.data)

  @messages.handler
  def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
    if self in event.plugins:
      self.handle.reload()

  @messages.handler
  def on_swarm_config(self, snapshot: user_messages.SwarmConfig) -> None:
    needs_rebuild = (
        snapshot.rebuild
        or snapshot.robot_count != self.robot_count
        or snapshot.seed != self.seed
    )
    self.robot_count = int(max(1, min(50, snapshot.robot_count)))
    self.seed = int(max(0, snapshot.seed))
    self.gait_mode = snapshot.gait_mode
    self.speed_scale = float(snapshot.speed_scale)
    self.avoidance = bool(snapshot.avoidance)
    self.auto_recover = bool(snapshot.auto_recover)
    self._apply_live_params()
    if needs_rebuild:
      self.reset_requested = True
      self.handle.reload()

  @messages.handler
  def on_bake(self, event: user_messages.BakeEvent) -> None:
    del event
    if self.spec is None:
      return
    SCENE_XML.write_text(self.spec.to_xml(), encoding='utf-8')
    self.handle.dispatch(messages.LoadModelEvent(path=str(SCENE_XML)))

  @messages.handler
  def on_pre_step(self, event: messages.PreStepEvent) -> None:
    self._last_step_t = time.perf_counter()
    if self.controller is not None:
      self.controller.maybe_step(event.model, event.data)

  @messages.handler
  def on_post_step(self, event: messages.PostStepEvent) -> None:
    now = time.perf_counter()
    dt_ms = (now - self._last_step_t) * 1000.0
    self._step_ms_ema = 0.90 * self._step_ms_ema + 0.10 * dt_ms
    if now - self._last_telemetry_t < 0.12:
      return
    self._last_telemetry_t = now
    sim_dt_ms = event.model.opt.timestep * 1000.0
    rtf = sim_dt_ms / max(self._step_ms_ema, 1e-3)
    c = self.controller
    self.handle.send_to_viewer(
        user_messages.SwarmTelemetry(
            sim_time=float(event.data.time),
            robot_count=self.robot_count,
            upright_count=c.upright_count if c else self.robot_count,
            walking_count=c.walking_count if c else 0,
            waving_count=c.waving_count if c else 0,
            avg_speed=c.avg_speed if c else 0.0,
            step_ms=self._step_ms_ema,
            rtf=rtf,
        )
    )
