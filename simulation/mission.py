from core.navigation import Navigator
from simulation.rover3d import ANGLES, RANGE


class Mission:
    def __init__(self, rover):
        self.rover = rover
        self.nav = Navigator()
        self.nav.observe(ANGLES, rover.dist, RANGE)
        self.tick = 0

    def step(self, command=None):
        r = self.rover
        if self.nav.goal is not None:
            command = self.nav.command(ANGLES, r.dist)
        before = r.data.qpos[-2:].mean()
        r.step(command)
        travel = .145*(r.data.qpos[-2:].mean()-before)
        self.nav.predict(travel, .02*r.data.sensordata[2])
        self.tick += 1
        if self.tick % 5 == 0:
            self.nav.observe(ANGLES, r.dist, RANGE)
