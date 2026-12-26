"""Nexora Mini control console. Hardware access requires explicit opt-in."""
import argparse
import math
import time

import cv2
import glfw
import mujoco as mj
import numpy as np
from OpenGL import GL

from core.mini import Pilot
from hardware.camera import Camera
from hardware.mini_link import MiniLink
from simulation.mini import MiniSim
from simulation.panels import front_frame


def draw_pixels(pixels, x):
    """Place bottom-up RGB data independently of MuJoCo's last viewport."""
    height, width = pixels.shape[:2]
    GL.glPushAttrib(GL.GL_ALL_ATTRIB_BITS)
    GL.glPushClientAttrib(GL.GL_CLIENT_PIXEL_STORE_BIT)
    try:
        GL.glDisable(GL.GL_SCISSOR_TEST)
        GL.glDisable(GL.GL_DEPTH_TEST)
        GL.glPixelStorei(GL.GL_UNPACK_ALIGNMENT, 1)
        GL.glWindowPos2i(x, 0)
        GL.glDrawPixels(width, height, GL.GL_RGB, GL.GL_UNSIGNED_BYTE, pixels)
    finally:
        GL.glPopClientAttrib()
        GL.glPopAttrib()


def panel(pilot, real, enabled, image, height, width):
    canvas = np.full((620,360,3), (15,25,37), np.uint8)
    mint, white, muted, amber = (76,232,193), (239,246,253), (157,182,205), (255,186,84)

    def label(s, y, color=white, size=.52, x=20):
        cv2.putText(canvas,s,(x,y),cv2.FONT_HERSHEY_SIMPLEX,size,color,1,cv2.LINE_AA)

    label('NEXORA   /   MINI',34,white,.72)
    label('HARDWARE' if real else 'SIMULATION',65,amber if real else mint)
    mode = 'AUTO' if pilot.auto else 'MANUAL' if pilot.armed else 'DISARMED'
    label(mode,65,amber if not pilot.armed else mint,x=216)
    if image is not None:
        canvas[86:266,20:340] = cv2.resize(image,(320,180))
    else:
        label('Camera offline',174,muted)
    label('ULTRASONIC    /    METRES',302,muted)
    for i, (name, d) in enumerate(zip(('Left','Front','Right'),pilot.ranges)):
        y = 335 + i*34
        label(name,y)
        label(f'{d:.2f}' if d else '--',y,x=97)
        cv2.rectangle(canvas,(162,y-11),(337,y),(40,58,77),-1)
        cv2.rectangle(canvas,(162,y-11),(162+int(min(4,max(0,d))*43),y),
                      mint if d>.38 else amber,-1)
    if not pilot.ranges.valid():
        label('Waiting for valid ranges',440,amber)
    elif min(pilot.ranges)<.09:
        label('Obstacle lockout',440,amber)
    else:
        a,b = pilot.wheels
        label(f'Demand    L {a:+.0%}     R {b:+.0%}',440,mint)
    label('Enter    Arm      Space    Stop',487)
    label('WASD   Drive     P    Auto / manual',517)
    label('Esc       Exit',547,muted)
    label('M    Switch mode' if enabled else 'Hardware locked',585,amber)
    return cv2.resize(canvas[::-1],(width,height))


def run(win, args):
    sim = MiniSim()
    pilot = Pilot(sim)
    real = False
    stream = None
    scene = mj.MjvScene(sim.model,maxgeom=1000)
    ctx = mj.MjrContext(sim.model,150)
    opts, cam = mj.MjvOption(), mj.MjvCamera()
    cam.distance, cam.elevation = 1.1, -29

    def key(window, code, scan, action, mods):
        nonlocal real, stream
        if action != glfw.PRESS:
            return
        if code == glfw.KEY_ESCAPE:
            pilot.stop()
            glfw.set_window_should_close(win, True)
        elif code == glfw.KEY_SPACE:
            pilot.stop()
        elif code == glfw.KEY_M and args.enable_hardware:
            pilot.stop()
            if real:
                pilot.switch(sim)
                if stream:
                    stream.close()
                stream = None
                real = False
            else:
                try:
                    pilot.switch(MiniLink())
                except OSError as exc:
                    print('Could not open hardware link:', exc)
                    return
                real = True
                if args.camera:
                    stream = Camera(args.camera)
        elif code == glfw.KEY_ENTER and pilot.ranges.valid() and min(pilot.ranges)>=.09:
            if not any(glfw.get_key(win,k) for k in keys):
                pilot.armed = True
        elif code == glfw.KEY_P and pilot.armed:
            pilot.auto = not pilot.auto
            pilot.turn = 0

    keys = (glfw.KEY_W,glfw.KEY_S,glfw.KEY_A,glfw.KEY_D)
    glfw.set_key_callback(win,key)
    glfw.set_window_focus_callback(win,lambda w,f: None if f else pilot.stop())
    last = time.monotonic()
    try:
        while not glfw.window_should_close(win):
            glfw.poll_events()
            if glfw.window_should_close(win):
                break
            now = time.monotonic()
            if now-last > .18 or not glfw.get_window_attrib(win,glfw.FOCUSED):
                pilot.stop()
            last = now
            w,s,a,d = [glfw.get_key(win,k) for k in keys]
            if (w and s) or (a and d) or glfw.get_key(win,glfw.KEY_SPACE):
                pilot.stop()
            pilot.tick(w-s,a-d)
            width,height = glfw.get_framebuffer_size(win)
            if width < 640 or height < 360:
                pilot.stop()
                glfw.wait_events_timeout(.05)
                continue
            side = (width//3)//4*4
            rect = mj.MjrRect(0,0,width-side,height)
            if real:
                image = stream.frame() if stream else None
                mj.mjr_rectangle(rect,.04,.07,.10,1.)
                if image is None:
                    mj.mjr_overlay(0,mj.mjtGridPos.mjGRID_TOPLEFT,rect,
                                   'Physical rover   /   No live camera','',ctx)
                else:
                    frame = cv2.resize(image[::-1],(rect.width,rect.height))
                    draw_pixels(frame, 0)
            else:
                image = front_frame(sim.model,sim.data,opts,scene,ctx)[::-1]
                cam.lookat[:] = sim.base.xpos
                cam.azimuth = math.degrees(math.atan2(sim.base.xmat[3],sim.base.xmat[0]))+28
                mj.mjv_updateScene(sim.model,sim.data,opts,None,cam,mj.mjtCatBit.mjCAT_ALL,scene)
                for start,end in sim.beams:
                    g = scene.geoms[scene.ngeom]
                    mj.mjv_initGeom(g,mj.mjtGeom.mjGEOM_LINE,np.zeros(3),start,
                                    np.eye(3).ravel(),np.float32([.15,.95,.8,.7]))
                    mj.mjv_connector(g,mj.mjtGeom.mjGEOM_LINE,2,start,end)
                    scene.ngeom += 1
                mj.mjr_render(rect,scene,ctx)
            pixels = panel(pilot,real,args.enable_hardware,image,height,side)
            draw_pixels(pixels, width-side)
            glfw.swap_buffers(win)
            time.sleep(max(0,.05-(time.monotonic()-now)))
    finally:
        pilot.drive.close()
        if stream:
            stream.close()
        ctx.free()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--enable-hardware',action='store_true')
    parser.add_argument('--camera',help='ESP32-CAM HTTP /capture URL')
    args = parser.parse_args()
    if not glfw.init():
        raise RuntimeError('A desktop display is required')
    try:
        win = glfw.create_window(1080,620,'Nexora One Mini',None,None)
        if not win:
            raise RuntimeError('OpenGL unavailable')
        glfw.make_context_current(win)
        glfw.swap_interval(1)
        run(win,args)
    finally:
        glfw.terminate()


if __name__ == '__main__':
    main()
