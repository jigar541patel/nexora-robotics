import unittest
from types import SimpleNamespace

import numpy as np

from core.navigation import Navigator, cell, plan
from hardware.ros_preview import scan_arrays
from simulation.mission import Mission
from simulation.rover3d import Rover
from vision.crates import annotate


class MissionTests(unittest.TestCase):
    def test_detour(self):
        r = Rover()
        mission = Mission(r)
        nav = mission.nav
        nav.target((8,0))
        for _ in range(1000):
            mission.step((0,0))
            for c in r.data.contact:
                self.assertIn(r.model.geom('ground').id, c.geom)
            if nav.status == 'Arrived':
                break
        self.assertEqual(nav.status, 'Arrived')
        actual = r.base.xpos[:2]+[4,0]
        self.assertLess(np.linalg.norm(actual-nav.xy), .15)
        self.assertLess(np.linalg.norm(actual-[8,0]), .25)

    def test_scan_matching_corrects_odometry_error(self):
        mission = Mission(Rover())
        mission.nav.predict(.1, 0.)
        for _ in range(5):
            mission.step((0,0))
        self.assertLess(np.linalg.norm(mission.nav.xy), .02)
    def test_blocked(self):
        nav = Navigator()
        nav.grid[120,130] = 5
        self.assertFalse(plan(nav.grid, cell((0,0)), cell((1,0)), 6))

    def test_sensor_input(self):
        msg = SimpleNamespace(ranges=[np.nan,.01,1.,np.inf,8.], angle_min=-1.,
                              angle_increment=.5, range_min=.1, range_max=8.)
        angles, d = scan_arrays(msg)
        np.testing.assert_allclose(angles,[0.,1.])
        np.testing.assert_allclose(d,[1.,8.])

    def test_camera(self):
        rgb = np.zeros((100,200,3), np.uint8)
        rgb[20:70,50:90] = [185,105,45]
        rgb[20:70,110:150] = [45,105,185]
        self.assertEqual(annotate(rgb)[1], [(50,20,40,50)])
