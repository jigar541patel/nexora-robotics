import unittest
import numpy as np

from simulation.rover3d import Rover


class RoverTests(unittest.TestCase):
    def test_laser_detects_crate_and_rear_wall(self):
        r = Rover()
        self.assertAlmostEqual(r.dist[0], 3.51)
        self.assertAlmostEqual(r.dist[90], 1.92)
        self.assertAlmostEqual(Rover([]).dist[0], 8.)

    def test_motors_and_reset(self):
        r = Rover()
        for _ in range(50):
            r.step((1., 0.))
        self.assertGreater(r.base.xpos[0], -3.2)
        for _ in range(100):
            r.step((0., 1.))
        self.assertGreater(r.base.xmat[3], .8)
        r.reset()
        self.assertEqual(r.data.time, 0.)
        self.assertAlmostEqual(r.dist[0], 3.51)

    def test_one_minute_avoidance(self):
        r = Rover()
        floor = r.model.geom('ground').id
        path = []
        for _ in range(3000):
            r.step()
            path.append(r.base.xpos.copy())
            for contact in r.data.contact:
                self.assertIn(floor, contact.geom)
        self.assertGreater(np.ptp(path, axis=0)[0], 8)
        self.assertGreater(np.ptp(path, axis=0)[1], 7)
