"""Shared frozen message definitions between sim_plugin.py and viewer_plugin.py."""

import dataclasses
from mujoco.studio import messages


@dataclasses.dataclass(frozen=True)
class SwarmConfig(messages.Snapshot):
  """UI -> sim: skatepark swarm parameters."""

  robot_count: int = 10
  seed: int = 42
  gait_mode: str = 'trot'  # 'trot', 'mixed', 'crawl'
  speed_scale: float = 1.0
  avoidance: bool = True
  auto_recover: bool = True
  rebuild: bool = False


@dataclasses.dataclass(frozen=True)
class WaveAllEvent(messages.Event):
  """UI -> sim: trigger an immediate friendly wave across upright robots."""


@dataclasses.dataclass(frozen=True)
class BakeEvent(messages.Event):
  """UI -> sim: write the current scene to scene.xml and load that file."""


@dataclasses.dataclass(frozen=True)
class SwarmTelemetry(messages.Snapshot):
  """sim -> UI: latest-wins runtime status of the R4 swarm."""

  sim_time: float = 0.0
  robot_count: int = 10
  upright_count: int = 10
  walking_count: int = 10
  waving_count: int = 0
  avg_speed: float = 0.0
  step_ms: float = 0.0
  rtf: float = 0.0
