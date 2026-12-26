"""Viewer-side Dear ImGui control panel for the R4 skatepark simulation."""

from __future__ import annotations

import messages as user_messages
from mujoco.studio import messages
from mujoco.studio import plugin
from mujoco.studio.app import plugins as app_plugins

imgui = app_plugins.imgui

GAIT_MODES = ('trot', 'mixed', 'crawl')

# (label, lookat, distance, azimuth, elevation)
CAMERA_PRESETS = (
    ('Overview', (0.0, 0.0, 0.2), 18.5, -132.0, -28.0),
    ('Pyramid', (0.0, -0.3, 0.3), 7.2, -138.0, -20.0),
    ('Bowl', (-5.2, 2.8, 0.25), 7.8, -110.0, -32.0),
    ('Street', (1.2, -2.5, 0.22), 8.2, -48.0, -18.0),
)


class ViewerPlugin(plugin.ViewerPlugin):
  """Resizable, unclipped Dear ImGui panel for configuring the R4 skatepark swarm."""

  robot_count: int = 10
  seed: int = 42
  gait_idx: int = 0
  speed_scale: float = 1.0
  avoidance: bool = True
  auto_recover: bool = True
  telemetry: user_messages.SwarmTelemetry = user_messages.SwarmTelemetry()
  window_open: bool = True

  @messages.handler
  def on_telemetry(self, snapshot: user_messages.SwarmTelemetry) -> None:
    self.telemetry = snapshot

  def _send_config(self, rebuild: bool = False) -> None:
    self.viewer.send_to_sim(
        user_messages.SwarmConfig(
            robot_count=self.robot_count,
            seed=self.seed,
            gait_mode=GAIT_MODES[self.gait_idx],
            speed_scale=self.speed_scale,
            avoidance=self.avoidance,
            auto_recover=self.auto_recover,
            rebuild=rebuild,
        )
    )

  def _apply_camera(self, lookat, distance: float, azimuth: float, elevation: float) -> None:
    cam = self.viewer.camera
    cam.lookat[:] = lookat
    cam.distance = distance
    cam.azimuth = azimuth
    cam.elevation = elevation

  @messages.handler
  def on_build_gui(self, event: messages.BuildGuiEvent) -> None:
    del event
    if not self.window_open:
      return
    imgui.SetNextWindowSize((370.0, 500.0), imgui.Cond.FirstUseEver)
    imgui.SetNextWindowSizeConstraints((320.0, 280.0), (760.0, 960.0))
    expanded, self.window_open = imgui.Begin(
        'R4 Skatepark Swarm###R4SkateparkWindow', self.window_open
    )
    try:
      if not expanded:
        return

      tbl_flags = int(imgui.TableFlags.SizingStretchProp) | int(imgui.TableFlags.NoPadOuterX)

      # Scene setup form
      if imgui.BeginTable('##scene_form', 2, tbl_flags):
        imgui.TableSetupColumn('Label', int(imgui.TableColumnFlags.WidthFixed))
        imgui.TableSetupColumn('Control', int(imgui.TableColumnFlags.WidthStretch))

        imgui.TableNextRow()
        imgui.TableNextColumn()
        imgui.AlignTextToFramePadding()
        imgui.TextUnformatted('Robot Count')
        imgui.TableNextColumn()
        imgui.SetNextItemWidth(-1.0)
        c_chg, new_count = imgui.SliderInt('##robot_count', self.robot_count, 1, 50)
        if c_chg:
          self.robot_count = new_count

        imgui.TableNextRow()
        imgui.TableNextColumn()
        imgui.AlignTextToFramePadding()
        imgui.TextUnformatted('Seed')
        imgui.TableNextColumn()
        imgui.SetNextItemWidth(-1.0)
        s_chg, new_seed = imgui.InputInt('##seed', self.seed)
        if s_chg:
          self.seed = max(0, new_seed)

        imgui.EndTable()

      # Primary scene action buttons
      if imgui.BeginTable('##scene_actions', 2, int(imgui.TableFlags.SizingStretchSame) | int(imgui.TableFlags.NoPadOuterX)):
        imgui.TableNextRow()
        imgui.TableNextColumn()
        if imgui.Button('Rebuild Park###RebuildParkBtn', (-1.0, 0.0)):
          self._send_config(rebuild=True)
        imgui.TableNextColumn()
        if imgui.Button('Scatter / Reset###ResetBtn', (-1.0, 0.0)):
          self.viewer.send_to_sim(messages.ResetEvent())

        imgui.TableNextRow()
        imgui.TableNextColumn()
        if imgui.Button('Wave All!###WaveAllBtn', (-1.0, 0.0)):
          self.viewer.send_to_sim(user_messages.WaveAllEvent())
        imgui.TableNextColumn()
        if imgui.Button('Bake XML###BakeBtn', (-1.0, 0.0)):
          self.viewer.send_to_sim(user_messages.BakeEvent())
        imgui.SetItemTooltip('Export the current skatepark\nand swarm to scene.xml.')
        imgui.EndTable()

      imgui.Separator()
      imgui.TextUnformatted('Live Swarm Behaviour')

      if imgui.BeginTable('##behaviour_form', 2, tbl_flags):
        imgui.TableSetupColumn('Label', int(imgui.TableColumnFlags.WidthFixed))
        imgui.TableSetupColumn('Control', int(imgui.TableColumnFlags.WidthStretch))

        imgui.TableNextRow()
        imgui.TableNextColumn()
        imgui.AlignTextToFramePadding()
        imgui.TextUnformatted('Gait')
        imgui.TableNextColumn()
        imgui.SetNextItemWidth(-1.0)
        g_chg, new_gait = imgui.Combo('##gait', self.gait_idx, list(GAIT_MODES))

        imgui.TableNextRow()
        imgui.TableNextColumn()
        imgui.AlignTextToFramePadding()
        imgui.TextUnformatted('Walk Speed')
        imgui.TableNextColumn()
        imgui.SetNextItemWidth(-1.0)
        sp_chg, new_speed = imgui.SliderFloat('##speed', self.speed_scale, 0.4, 1.6)

        imgui.EndTable()

      av_chg, new_av = imgui.Checkbox('Avoidance', self.avoidance)
      imgui.SameLine()
      rc_chg, new_rc = imgui.Checkbox('Auto-Righting', self.auto_recover)
      if g_chg or sp_chg or av_chg or rc_chg:
        self.gait_idx = new_gait
        self.speed_scale = new_speed
        self.avoidance = new_av
        self.auto_recover = new_rc
        self._send_config(rebuild=False)

      imgui.Separator()
      imgui.TextUnformatted('Camera Presets')
      if imgui.BeginTable('##camera_grid', 2, int(imgui.TableFlags.SizingStretchSame) | int(imgui.TableFlags.NoPadOuterX)):
        for i, (label, lookat, dist, az, el) in enumerate(CAMERA_PRESETS):
          if i % 2 == 0:
            imgui.TableNextRow()
          imgui.TableNextColumn()
          if imgui.Button(f'{label}###CamPreset_{label}', (-1.0, 0.0)):
            self._apply_camera(lookat, dist, az, el)
        imgui.EndTable()

      imgui.Separator()
      imgui.TextUnformatted('Telemetry')
      t = self.telemetry
      if imgui.BeginTable('##telemetry_tbl', 2, tbl_flags):
        imgui.TableSetupColumn('Key', int(imgui.TableColumnFlags.WidthFixed))
        imgui.TableSetupColumn('Val', int(imgui.TableColumnFlags.WidthStretch))
        rows = (
            ('Sim Time', f'{t.sim_time:.1f} s'),
            ('Step Speed', f'{t.step_ms:.2f} ms ({t.rtf:.2f}x RT)'),
            ('Upright', f'{t.upright_count} / {t.robot_count}'),
            ('Walking / Waving', f'{t.walking_count} / {t.waving_count}'),
            ('Avg Speed', f'{t.avg_speed:.2f} m/s'),
        )
        for k, v in rows:
          imgui.TableNextRow()
          imgui.TableNextColumn()
          imgui.TextUnformatted(k)
          imgui.TableNextColumn()
          imgui.TextUnformatted(v)
        imgui.EndTable()
    finally:
      imgui.End()
