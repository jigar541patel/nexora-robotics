"""Shared two-wheel control. Wheel demands are normalized, ranges in metres."""
from typing import NamedTuple, Protocol
import math

STOP = (0, 0)


class Sonar(NamedTuple):
    left: float
    front: float
    right: float

    def valid(self):
        return all(math.isfinite(d) and .02 <= d <= 4 for d in self)


class Drive(Protocol):
    def exchange(self, wheels: tuple[float, float]) -> Sonar: ...
    def close(self) -> None: ...


class Pilot:
    def __init__(self, drive: Drive):
        self.drive = drive
        self.ranges = Sonar(0, 0, 0)
        self.stop()

    def stop(self):
        self.armed = self.auto = False
        self.turn = 0
        self.wheels = STOP

    def switch(self, drive: Drive):
        self.stop()
        self.drive.close()
        self.drive = drive
        self.ranges = Sonar(0, 0, 0)

    def decide(self, forward, steer):
        left, front, right = self.ranges
        if not self.armed or not self.ranges.valid() or min(self.ranges) < .09:
            return STOP
        if forward or steer:
            self.auto = False
        if self.auto:
            if front < .38 or min(left, right) < .2:
                self.turn = 1 if left > right else -1
            if front > .5 and min(left, right) > .24:
                self.turn = 0
            forward, steer = (0, self.turn) if self.turn else (1, 0)
        if forward > 0 and front < .25:
            forward = 0
        # Reduced reverse demand because there is no rear sensor.
        v = .8 if forward > 0 else -.4 if forward < 0 else 0
        w = .48*steer
        scale = max(1, abs(v)+abs(w))
        return (v-w)/scale, (v+w)/scale

    def tick(self, forward=0, steer=0):
        self.wheels = self.decide(forward, steer)
        try:
            self.ranges = self.drive.exchange(self.wheels)
        except (OSError, ValueError):
            self.ranges = Sonar(0, 0, 0)
        if not self.ranges.valid() or min(self.ranges) < .09:
            self.stop()
