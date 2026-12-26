import math


class Robot:

    def __init__(self):
        self.x = 0
        self.y = 0
        self.speed = 1
        self.direction = 0

    def get_radius(self):
        return 29

    def get_position(self):
        return self.x, self.y

    def set_position(self, x, y):
        self.x = x
        self.y = y

    def set_direction(self, direction):
        self.direction = direction % 360

    def point_ahead(self, distance):
        """Return the position ahead of the robot without moving it."""
        rad = math.radians(self.direction)
        return (
            self.x + distance * math.cos(rad),
            self.y + distance * math.sin(rad),
        )

    def move_forward(self, distance):
        self.set_position(*self.point_ahead(distance))

    def move_backward(self, distance):
        self.move_forward(-distance)

    def turn_left(self, angle):
        self.set_direction(self.direction - angle)

    def turn_right(self, angle):
        self.set_direction(self.direction + angle)
