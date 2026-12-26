"""Interactive MuJoCo viewer for the Nexora rover."""
import math
import time

import glfw
import cv2
from simulation.mission import Mission
from simulation.panels import map_image, front_frame
from core.navigation import metric, N
import mujoco as mj
import numpy as np

from simulation.rover3d import Rover, RANGE


def lasers(scene, rover):
    for ray, distance in zip(rover.rays[::4], rover.dist[::4]):
        if distance >= RANGE:
            continue
        geom = scene.geoms[scene.ngeom]
        color = [1, .3, .1, .7] if distance < 1 else [.1, .95, .83, .35]
        mj.mjv_initGeom(geom, mj.mjtGeom.mjGEOM_LINE, np.zeros(3),
                        rover.origin, np.eye(3).ravel(), np.array(color, np.float32))
        mj.mjv_connector(geom, mj.mjtGeom.mjGEOM_LINE, 1.5,
                         rover.origin + .11*ray, rover.origin + distance*ray)
        scene.ngeom += 1


def run(window):
    rover = Rover()
    mission = Mission(rover)
    model, data = rover.model, rover.data
    scene = mj.MjvScene(model, maxgeom=1000)
    context = mj.MjrContext(model, mj.mjtFontScale.mjFONTSCALE_150)
    camera = mj.MjvCamera()
    options = mj.MjvOption()
    auto, show, paused, view = True, True, False, 0

    panel = 0
    frame = None
    capture = -1

    def click(window, button, action, mods):
        nonlocal auto
        if action != glfw.PRESS or button != glfw.MOUSE_BUTTON_LEFT or not panel:
            return
        x, y = glfw.get_cursor_pos(window)
        w, h = glfw.get_window_size(window)
        width, height = glfw.get_framebuffer_size(window)
        u = x*width/w - width + panel
        v = panel - y*height/h
        if 0 <= u < panel and 0 <= v < panel:
            mission.nav.target(metric((u*N/panel, v*N/panel)))
            auto = False

    glfw.set_mouse_button_callback(window, click)

    def press(window, key, scancode, action, mods):
        nonlocal auto, show, paused, view, mission, capture
        if action != glfw.PRESS:
            return
        if key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)
        elif key == glfw.KEY_C:
            view = (view + 1) % 3
        elif key == glfw.KEY_L:
            show = not show
        elif key == glfw.KEY_SPACE:
            paused = not paused
        elif key == glfw.KEY_P:
            mission.nav.target(None)
            auto = not auto
            rover.turn = 0
        elif key in (glfw.KEY_G, glfw.KEY_H):
            mission.nav.target((8,0) if key == glfw.KEY_G else (0,0))
            auto = False
        elif key == glfw.KEY_R:
            rover.reset()
            mission = Mission(rover)
            capture = -1
            paused, auto = False, True

    glfw.set_key_callback(window, press)

    def held(a, b):
        return int(bool(glfw.get_key(window, a) or glfw.get_key(window, b)))

    last = time.monotonic()
    elapsed = 0
    while not glfw.window_should_close(window):
        glfw.poll_events()
        now = time.monotonic()
        elapsed += min(now-last, .1)
        last = now
        drive = held(glfw.KEY_W, glfw.KEY_UP) - held(glfw.KEY_S, glfw.KEY_DOWN)
        turn = held(glfw.KEY_A, glfw.KEY_LEFT) - held(glfw.KEY_D, glfw.KEY_RIGHT)
        if (drive or turn) and not paused:
            auto = False
            mission.nav.target(None)
        while elapsed >= .02:
            if not paused:
                mission.step(None if auto else (drive*1.1, turn*1.7))
            elapsed -= .02

        width, height = glfw.get_framebuffer_size(window)
        if width < 320 or height < 180:
            glfw.wait_events_timeout(.1)
            continue
        panel = min(width//3, height//2) // 4 * 4
        if capture < 0 or mission.tick-capture >= 5:
            frame = front_frame(model, data, options, scene, context)
            capture = mission.tick
        yaw = math.degrees(math.atan2(rover.base.xmat[3], rover.base.xmat[0]))
        camera.lookat[:] = (0, 0, 0) if view == 2 else rover.base.xpos
        camera.distance = [2.65, 4.8, 14][view]
        camera.elevation = [-26, -55, -89][view]
        camera.azimuth = [yaw + 38, 90, 90][view]
        mj.mjv_updateScene(model, data, options, None, camera, mj.mjtCatBit.mjCAT_ALL, scene)
        if show:
            lasers(scene, rover)
        rect = mj.MjrRect(0, 0, *glfw.get_framebuffer_size(window))
        mj.mjr_render(rect, scene, context)
        mj.mjr_drawPixels(map_image(mission.nav, panel).ravel(), None,
                          mj.MjrRect(width-panel,height-panel,panel,panel), context)
        fh = panel*9//16
        mj.mjr_drawPixels(cv2.resize(frame, (panel,fh)).ravel(), None,
                          mj.MjrRect(width-panel,height-panel-fh-4,panel,fh), context)
        mode = 'PAUSED' if paused else 'AUTONOMOUS' if auto else mission.nav.status if mission.nav.status != 'Idle' else 'MANUAL'
        speed = np.linalg.norm(data.qvel[:2])
        mj.mjr_overlay(0, mj.mjtGridPos.mjGRID_TOPLEFT, rect,
                       f'NEXORA  /  ONE     {mode}\nSpeed   {speed:.2f} m/s\nLiDAR   {rover.dist.min():.2f} m nearest\nClick map for goal   G  East   H  Home',
                       '', context)
        mj.mjr_overlay(0, mj.mjtGridPos.mjGRID_BOTTOMLEFT, rect,
                       'WASD  Drive     P  Auto     C  Camera     L  LiDAR     Space  Pause     R  Reset     Esc  Exit',
                       '', context)
        glfw.swap_buffers(window)
    context.free()


def main():
    if not glfw.init():
        raise RuntimeError('GLFW needs a desktop display')
    try:
        glfw.window_hint(glfw.SAMPLES, 4)
        window = glfw.create_window(1152, 720, 'Nexora One | 3D Warehouse', None, None)
        if not window:
            raise RuntimeError('Could not create OpenGL window')
        glfw.make_context_current(window)
        glfw.swap_interval(1)
        run(window)
    finally:
        glfw.terminate()


if __name__ == '__main__':
    main()
