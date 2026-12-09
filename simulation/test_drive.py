"""Interactive R4 test drive with the same physics and routines as the measured trials."""
import argparse
import math
import time

from drive import Robot
from routines import LEGS
import glfw
import mujoco
import numpy as np


FIXTURES = {"F1": "stand", "F2": "park", "F3": "knee", "F4": "inverted",
            "F5": "ascent", "F6": "descent"}
ACTIONS = {"P": "on", "O": "off", "H": "hello", "K": "knee",
           "R": "roll", "U": "ascent", "J": "descent", "X": "stand"}


def interactive(seconds=None, hidden=False):
    robot = Robot()
    if not glfw.init():
        raise RuntimeError("GLFW could not initialise the graphics display.")
    window = context = None
    try:
        if hidden:
            glfw.window_hint(glfw.VISIBLE, glfw.FALSE)
        window = glfw.create_window(1280, 800, "R4 quadruped | scripted test drive", None, None)
        if not window:
            raise RuntimeError("Could not open the R4 simulator window.")
        glfw.make_context_current(window)
        glfw.swap_interval(1)
        scene = mujoco.MjvScene(robot.m, maxgeom=1200)
        context = mujoco.MjrContext(robot.m, mujoco.mjtFontScale.mjFONTSCALE_150)
        option = mujoco.MjvOption()
        option.geomgroup[3] = 0
        camera = mujoco.MjvCamera()
        camera.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        camera.trackbodyid = robot.tray
        camera.distance, camera.azimuth, camera.elevation = 1.22, 55, -21
        selected, sign, fixture, paused = 0, -1, "stand", False
        awaiting_ascent = False
        last_mouse = glfw.get_cursor_pos(window)
        names = {getattr(glfw, "KEY_" + n): n for n in (*FIXTURES, *ACTIONS)}

        def on_key(_window, key, _scan, action, _mods):
            nonlocal selected, sign, fixture, paused, awaiting_ascent
            if action != glfw.PRESS:
                return
            name = names.get(key)
            if key == glfw.KEY_ESCAPE:
                glfw.set_window_should_close(window, True)
            elif key == glfw.KEY_SPACE:
                paused = not paused
            elif key == glfw.KEY_C:
                option.geomgroup[3] = 1 - option.geomgroup[3]
            elif key == glfw.KEY_TAB:
                selected = (selected + 1) % 4
            elif key == glfw.KEY_B:
                sign = -sign
            elif key in (glfw.KEY_1, glfw.KEY_2):
                robot.gait = "crawl" if key == glfw.KEY_1 else "trot"
            elif name in FIXTURES or key == glfw.KEY_BACKSPACE:
                if name in FIXTURES:
                    fixture = FIXTURES[name]
                robot.reset(fixture, selected, sign)
                awaiting_ascent = fixture == "ascent"
            elif name in ACTIONS:
                awaiting_ascent = False
                if name == "K" and fixture != "knee":
                    robot.selected = selected
                robot.start(ACTIONS[name])

        def on_mouse(_window, x, y):
            nonlocal last_mouse
            if glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_LEFT) == glfw.PRESS:
                camera.azimuth -= .3 * (x - last_mouse[0])
                camera.elevation = np.clip(camera.elevation + .3 * (y - last_mouse[1]), -89, 89)
            last_mouse = x, y

        def scroll(_window, _x, y):
            camera.distance = np.clip(camera.distance * math.exp(-.1*y), .3, 6)

        glfw.set_key_callback(window, on_key)
        glfw.set_cursor_pos_callback(window, on_mouse)
        glfw.set_scroll_callback(window, scroll)
        started = previous = time.perf_counter()
        remaining = 0.
        while not glfw.window_should_close(window):
            glfw.poll_events()
            now = time.perf_counter()
            focused = bool(glfw.get_window_attrib(window, glfw.FOCUSED))

            def down(name):
                return int(focused and glfw.get_key(window, getattr(glfw, "KEY_"+name)) == glfw.PRESS)

            robot.request[:] = (down("W")-down("S"), down("A")-down("D"), down("Q")-down("E"))
            if np.any(robot.request):
                awaiting_ascent = False
            if awaiting_ascent:
                remaining = 0.
            elif not paused:
                remaining += min(now-previous, .05)
            previous = now
            while remaining >= robot.dt:
                robot.tick()
                remaining -= robot.dt
            width, height = glfw.get_framebuffer_size(window)
            if width and height:
                viewport = mujoco.MjrRect(0, 0, width, height)
                mujoco.mjv_updateScene(robot.m, robot.d, option, None, camera,
                                      mujoco.mjtCatBit.mjCAT_ALL, scene)
                mujoco.mjr_render(viewport, scene, context)
                labels = ("W/S forward/back   A/D strafe   Q/E turn\n1 crawl   2 trot   X stand\n"
                          "P power on   O park/off   H hello\nK recover knee   R roll   U up   J down\n"
                          "F1 standing   F2 parked   F3 on knee   F4 inverted\n"
                          "F5 foot of stairs   F6 top landing\nTab select knee   B flip shin   Backspace reset fixture\n"
                          "Space pause   C collision shapes   Drag orbit   Wheel zoom   Esc quit")
                info = (f"R4    {robot.mode.upper()}    {robot.gait}    {'PAUSED' if paused else ''}\n"
                        f"Motor outputs {'enabled' if robot.powered else 'off'}    Tilt {robot.tilt:.1f} deg\n"
                        f"Next knee fixture   {LEGS[selected]}   {'inward' if sign>0 else 'outward'}\n"
                        f"Position   {robot.d.qpos[0]:+.2f}, {robot.d.qpos[1]:+.2f}, {robot.d.qpos[2]:.2f} m\n"
                        f"Peak motor torque now   {np.max(np.abs(robot.d.ctrl[robot.act])):.2f} Nm\n"
                        f"{'Press U to climb' if awaiting_ascent else ''}"
                        f"{robot.result}")
                for pos, msg in [(mujoco.mjtGridPos.mjGRID_TOPLEFT, info),
                                 (mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, labels)]:
                    mujoco.mjr_overlay(mujoco.mjtFont.mjFONT_NORMAL, pos, viewport, msg, "", context)
                glfw.swap_buffers(window)
            if seconds is not None and now-started >= seconds:
                break
    finally:
        if context is not None:
            context.free()
        if window is not None:
            glfw.destroy_window(window)
        glfw.terminate()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, help="close after this many wall-clock seconds")
    parser.add_argument("--hidden", action="store_true", help="exercise the renderer in a hidden window")
    args = parser.parse_args()
    interactive(args.seconds, args.hidden)
