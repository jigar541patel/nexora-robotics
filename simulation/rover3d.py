"""Differential drive rover, warehouse and planar laser scanner. SI units."""
import math
import mujoco as mj
import numpy as np

CRATES = [(0, 0), (0, 1), (-3, 2), (3, -2), (3, 1), (-2, -2)]
ANGLES = np.arange(180) * math.pi / 90
RANGE = 8.


def warehouse(crates):
    boxes = ''
    for x, y in crates:
        boxes += f'<body pos="{x} {y} .5"><geom type="box" size=".49 .49 .5" rgba=".69 .39 .17 1"/>'
        for offset in (-.34, .34):
            boxes += f'<geom type="box" size=".035 .497 .506" pos="{offset} 0 0" rgba=".19 .22 .25 1"/>'
        boxes += '</body>'
    wheels = ''
    for side, name in [(1, 'left'), (-1, 'right')]:
        wheels += f"""
        <body name="{name}" pos="0 {side*.275} 0">
          <joint type="hinge" name="{name}" axis="0 1 0"/>
          <geom type="cylinder" size=".145 .05" euler="90 0 0" mass="1" material="rubber" condim="3"/>
          <geom type="cylinder" size=".092 .052" euler="90 0 0" material="silver" class="trim"/>
          <geom type="cylinder" size=".052 .054" euler="90 0 0" material="dark" class="trim"/>
        """
        for i in range(24):
            a = i*math.pi/12
            wheels += f'<geom type="box" size=".012 .051 .005" pos="{.144*math.sin(a)} 0 {.144*math.cos(a)}" euler="0 {15*i} 0" material="dark" class="trim"/>'
        wheels += '</body>'
    return f"""
<mujoco>
<option timestep=".002" integrator="implicitfast"/>
<visual><headlight ambient=".48 .48 .5" diffuse=".55 .55 .55"/>
<map znear=".005"/></visual>
<asset>
  <texture name="tiles" type="2d" builtin="checker" mark="edge" width="512" height="512"
           rgb1=".32 .38 .44" rgb2=".34 .4 .46" markrgb=".18 .23 .29"/>
  <material name="floor" texture="tiles" texrepeat="6 5" reflectance=".08"/>
  <material name="silver" rgba=".83 .87 .91 1" specular=".7"/>
  <material name="dark" rgba=".105 .14 .18 1"/>
  <material name="rubber" rgba=".035 .045 .055 1"/>
  <material name="led" rgba=".1 .96 .81 1" emission=".7"/>
</asset>
<default>
 <default class="robot"><geom group="1"/>
  <default class="trim"><geom mass="0" contype="0" conaffinity="0"/></default>
 </default>
</default>
<worldbody>
 <light pos="-2 -2 7" dir=".25 .25 -1" type="directional"/>
 <geom name="ground" type="plane" size="6 5 .1" material="floor"/>
 <geom type="box" pos="0 -5 .35" size="6 .08 .35" material="dark"/>
 <geom type="box" pos="0 5 .35" size="6 .08 .35" material="dark"/>
 <geom type="box" pos="-6 0 .35" size=".08 5 .35" material="dark"/>
 <geom type="box" pos="6 0 .35" size=".08 5 .35" material="dark"/>
 {boxes}
 <body name="base" pos="-4 0 .15" childclass="robot">
  <freejoint/>
  <camera name="front" pos=".35 0 .19" xyaxes="0 -1 0 .08 0 1" fovy="65"/>
  <site name="imu" size=".005"/>
  <geom type="box" size=".34 .22 .085" pos="0 0 .035" material="dark" mass="10"/>
  <geom type="box" size=".31 .215 .05" pos="0 0 .155" material="silver" mass="3"/>
  <geom type="sphere" size=".045" pos=".28 0 -.099" priority="1" friction=".01" mass=".1"/>
  <geom type="sphere" size=".045" pos="-.28 0 -.099" priority="1" friction=".01" mass=".1"/>
  <geom type="cylinder" size=".106 .04" pos="0 0 .245" material="dark" mass=".5"/>
  <geom type="cylinder" size=".108 .014" pos="0 0 .268" material="led" class="trim"/>
  <geom type="cylinder" size=".097 .012" pos="0 0 .297" material="silver" class="trim"/>
  <geom type="box" size=".015 .19 .032" pos=".31 0 .155" material="rubber" class="trim"/>
  <geom type="box" size=".016 .045 .013" pos=".313 .13 .155" material="led" class="trim"/>
  <geom type="box" size=".016 .045 .013" pos=".313 -.13 .155" material="led" class="trim"/>
  <geom type="box" size=".01 .17 .013" pos="-.315 0 .155" rgba="1 .12 .04 1" class="trim"/>
  {wheels}
 </body>
</worldbody>
<sensor><gyro site="imu"/></sensor>
<actuator>
 <velocity joint="left" kv="4" forcerange="-4 4"/>
 <velocity joint="right" kv="4" forcerange="-4 4"/>
</actuator>
</mujoco>"""


class Rover:
    def __init__(self, crates=CRATES):
        self.model = mj.MjModel.from_xml_string(warehouse(crates))
        self.data = mj.MjData(self.model)
        self.base = self.data.body('base')
        self.dist = np.empty(len(ANGLES))
        self.ids = np.empty(len(ANGLES), dtype=np.int32)
        self.reset()

    def reset(self):
        mj.mj_resetData(self.model, self.data)
        mj.mj_forward(self.model, self.data)
        self.turn = 0
        self.scan()

    def scan(self):
        rot = self.base.xmat.reshape(3, 3)
        self.origin = self.base.xpos + .268*rot[:, 2]
        rays = np.column_stack((np.cos(ANGLES), np.sin(ANGLES), np.zeros_like(ANGLES)))
        self.rays = rays @ rot.T
        mj.mj_multiRay(self.model, self.data, self.origin, self.rays.ravel(),
                       np.array([1,0,0,0,0,0], dtype=np.uint8), True, -1,
                       self.ids, self.dist, None, len(ANGLES), RANGE)
        self.dist[self.dist < 0] = RANGE
        np.minimum(self.dist, RANGE, out=self.dist)

    def navigate(self):
        # Check the swept width of the rover, including steering clearance.
        ahead = self.dist * np.cos(ANGLES)
        corridor = (ahead > 0) & (abs(self.dist * np.sin(ANGLES)) < .53)
        self.clearance = ahead[corridor].min(initial=RANGE)
        if self.clearance < 1.05 and not self.turn:
            self.turn = 1 if self.dist[15:55].mean() >= self.dist[-54:-14].mean() else -1
        if self.turn and self.clearance < 1.75:
            return 0, self.turn * 1.4
        self.turn = 0
        return min(1.1, self.clearance - .55), 0

    def step(self, manual=None):
        v, yaw = self.navigate() if manual is None else manual
        self.data.ctrl[:] = [(v - .275*yaw)/.145, (v + .275*yaw)/.145]
        mj.mj_step(self.model, self.data, nstep=10)
        mj.mj_forward(self.model, self.data)
        self.scan()
