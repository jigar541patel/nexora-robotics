import cv2
import mujoco as mj
import numpy as np

from core.navigation import cell, N
from vision.crates import annotate


def map_image(nav, size):
    image = np.full((N,N,3), (24,35,46), np.uint8)
    image[nav.grid < 0] = (84,104,120)
    image[nav.grid >= 2] = (245,196,112)
    if nav.path:
        cv2.polylines(image, [np.int32(nav.path)], False, (60,234,199), 2)
    if nav.goal is not None:
        cv2.circle(image, cell(nav.goal), 4, (255,106,92), 2)
    tip = nav.xy + .85*np.array([np.cos(nav.yaw),np.sin(nav.yaw)])
    cv2.circle(image, cell(nav.xy), 3, (255,255,255), -1)
    cv2.line(image, cell(nav.xy), cell(tip), (255,255,255), 2)
    return cv2.resize(image, (size,size), interpolation=cv2.INTER_NEAREST)


def front_frame(model, data, options, scene, context):
    cam = mj.MjvCamera()
    cam.type = mj.mjtCamera.mjCAMERA_FIXED
    cam.fixedcamid = model.camera('front').id
    mj.mjv_updateScene(model, data, options, None, cam, mj.mjtCatBit.mjCAT_ALL, scene)
    rect = mj.MjrRect(0,0,320,180)
    mj.mjr_render(rect, scene, context)
    pixels = np.empty((180,320,3), np.uint8)
    mj.mjr_readPixels(pixels, None, rect, context)
    marked, _ = annotate(pixels[::-1].copy())
    return marked[::-1].copy()
