"""Approximate 2WD budget chassis. The controller only sees three sonar cones."""
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj

from core.mini import Sonar
from simulation.rover3d import warehouse

RADIUS = .0325
TRACK = .14
SPEED = .26


def mini_xml():
    root = ET.fromstring(warehouse([(-2,0), (1,1), (1,-2), (-3,2)]))
    world = root.find('worldbody')
    body = world.find("body[@name='base']")
    body.clear()
    body.attrib.update(name="base", pos="-4 0 .033", childclass="robot")
    ET.SubElement(body, 'freejoint')
    ET.SubElement(body, 'camera', name='front', pos='.103 0 .08',
                  xyaxes='0 -1 0 .08 0 1', fovy='62')
    ET.SubElement(body, 'site', name='imu', size='.003')
    for pos, size, material, mass in [
        ('0 0 .009','.099 .057 .009','dark','.2'),
        ('-.025 0 .032','.05 .043 .014','silver','.18'),
        ('.052 0 .035','.025 .025 .016','dark','.05'),
        ('.053 0 .052','.02 .004 .002','led','.002'),
    ]:
        ET.SubElement(body,'geom', type='box', pos=pos, size=size, material=material, mass=mass)
    for y, angle in [(.045,40),(0,0),(-.045,-40)]:
        ET.SubElement(body,'geom', type='cylinder', pos=f'.093 {y} .044',
                      size='.013 .01', euler=f'0 90 {angle}', material='silver', mass='.01')
    for x in (-.081,.081):
        ET.SubElement(body,'geom', type='sphere', pos=f'{x} 0 -.02', size='.0124',
                      priority='1', friction='.01', mass='.01')
    for name, y in [('left',TRACK/2), ('right',-TRACK/2)]:
        wheel = ET.SubElement(body,'body', name=name, pos=f'0 {y} 0')
        ET.SubElement(wheel,'joint', name=name, type='hinge', axis='0 1 0')
        ET.SubElement(wheel,'geom', type='cylinder', size=f'{RADIUS} .011',
                      euler='90 0 0', material='rubber', mass='.045')
        ET.SubElement(wheel,'geom', type='cylinder', size='.021 .012',
                      euler='90 0 0', material='silver', **{'class':'trim'})
    for motor in root.find('actuator'):
        motor.attrib.update(kv='.03', forcerange='-.08 .08')
    return ET.tostring(root, encoding='unicode')


class MiniSim:
    def __init__(self):
        self.model = mj.MjModel.from_xml_string(mini_xml())
        self.data = mj.MjData(self.model)
        self.base = self.data.body('base')
        self.bearings = np.radians(np.array([40,0,-40])[:,None]+np.linspace(-7,7,7))
        mj.mj_forward(self.model, self.data)

    def exchange(self, wheels):
        self.data.ctrl[:] = np.asarray(wheels)*SPEED/RADIUS
        mj.mj_step(self.model, self.data, nstep=25)
        mj.mj_forward(self.model, self.data)
        rot = self.base.xmat.reshape(3,3)
        distances = []
        self.beams = []
        for y, angles in zip((.045,0,-.045), self.bearings):
            origin = self.base.xpos + rot @ [.103,y,.044]
            rays = np.column_stack((np.cos(angles),np.sin(angles),np.zeros(7))) @ rot.T
            d = np.empty(7)
            mj.mj_multiRay(self.model,self.data,origin,rays.ravel(),
                           np.array([1,0,0,0,0,0],np.uint8),True,-1,
                           np.empty(7,np.int32),d,None,7,4.)
            d[d<0] = 4.
            distance = min(4., d.min())
            distances.append(distance)
            self.beams.append((origin, origin+rays[d.argmin()]*distance))
        return Sonar(*distances)

    def close(self):
        self.data.ctrl[:] = 0
