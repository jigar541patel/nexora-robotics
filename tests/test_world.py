import unittest
from simulation.world import World, ROUTE


class WorldTests(unittest.TestCase):
    def test_patrol(self):
        world = World()
        visited = set()
        for _ in range(1500):
            world.update(1/60)
            self.assertFalse(world.blocked)
            visited.add(world.target)
        self.assertEqual(visited, set(range(len(ROUTE))))

    def test_controls(self):
        world = World()
        world.update(.6, turn=-1)
        self.assertFalse(world.auto)
        world.update(.1, drive=1)
        self.assertAlmostEqual(world.robot.y, 394.5)
        world.update(.1, drive=-1)
        self.assertAlmostEqual(world.robot.y, 410)
        world.paused = True
        world.update(.1, drive=1, turn=1)
        self.assertEqual(world.robot.direction, 270)
        self.assertAlmostEqual(world.robot.y, 410)

    def test_stops_at_crate_and_wall(self):
        world = World()
        world.update(4, drive=-1)
        self.assertTrue(world.blocked)
        self.assertAlmostEqual(world.robot.x, 379, delta=2)
        world.update(5, drive=1)
        self.assertTrue(world.blocked)
        self.assertAlmostEqual(world.robot.x, 946, delta=2)
