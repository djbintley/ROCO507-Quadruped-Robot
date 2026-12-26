"""Standalone launcher for the R4 MuJoCo Studio skatepark simulation.

Double-click Start_Skatepark.bat (Windows) or run:
    python run_skatepark.py [--mode web|native] [--robots 10] [--seed 42]
"""

from __future__ import annotations

import argparse
import pathlib
import sys
import threading

_HERE = pathlib.Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
  sys.path.insert(0, str(_HERE))

from mujoco.studio import app as studio_app
from mujoco.studio import launch_native
from mujoco.studio import launch_web
from mujoco.studio import messages
from mujoco.studio import viewer_protocol
import sim_plugin
import viewer_plugin


def _run_with_launcher(launcher, config: viewer_protocol.ViewerConfig, plugins, test_seconds: float | None) -> None:
  if test_seconds is None:
    launcher.run(config, plugins=plugins)
    return

  stop_event = threading.Event()
  with launcher.launch(config, plugins=plugins) as handle:
    handle.dispatch(messages.LoadModelEvent(path=''))

    def _stop_later() -> None:
      stop_event.set()
      if hasattr(handle, 'request_stop'):
        handle.request_stop()

    timer = threading.Timer(test_seconds, _stop_later)
    timer.daemon = True
    timer.start()
    try:
      while handle.is_running() and not stop_event.is_set():
        handle.sync()
    finally:
      timer.cancel()


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument(
      '--mode',
      choices=('native', 'web'),
      default='web',
      help='Viewer backend: web browser (default) or native desktop window.',
  )
  parser.add_argument('--robots', type=int, default=10, help='Number of R4 robots (1-50).')
  parser.add_argument('--seed', type=int, default=42, help='Random seed for spawning and wandering.')
  parser.add_argument('--no-browser', action='store_true', help='Do not auto-open browser in web mode.')
  parser.add_argument(
      '--test-seconds',
      type=float,
      default=None,
      help='Automatically exit after N seconds (for smoke tests).',
  )
  args = parser.parse_args()

  sp = sim_plugin.SimPlugin()
  sp.robot_count = max(1, min(50, args.robots))
  sp.seed = max(0, args.seed)
  vp = viewer_plugin.ViewerPlugin()
  vp.robot_count = sp.robot_count
  vp.seed = sp.seed

  # Hide MuJoCo Studio's narrow default sidebars on launch so the viewport is clean
  # and our resizable control window never gets clipped; still toggleable from View menu.
  app_cfg = studio_app.Config(show_options=False, show_inspector=False)
  plugins = [studio_app.App(app_cfg), *studio_app.SIM_PLUGINS, sp, vp]

  if args.mode == 'native':
    config = viewer_protocol.ViewerConfig(
        title='R4 Skatepark Swarm',
        width=1440,
        height=900,
        hot_reload='all',
    )
    try:
      _run_with_launcher(launch_native, config, plugins, args.test_seconds)
      return
    except Exception as exc:  # pylint: disable=broad-exception-caught
      print(f'[run_skatepark] Native viewer failed ({exc}); falling back to web viewer...')

  web_config = viewer_protocol.ViewerConfig(
      title='R4 Skatepark Swarm',
      http_port=0,
      open_browser=not args.no_browser,
      hot_reload='all',
  )
  _run_with_launcher(launch_web, web_config, plugins, args.test_seconds)


if __name__ == '__main__':
  main()
