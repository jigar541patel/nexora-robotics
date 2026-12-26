from  simulation.robot import Robot



robot = Robot()

print("Initial Position:",robot.get_position())

robot.move_forward(10)

print("After moving forward",robot.get_position())

robot.move_backward(5)

print("Moving Backward",robot.get_position())

robot.turn_left(90)
print("Direction after left turn:", robot.direction)

print("Turning Left",robot.get_position())

robot.turn_right(45)

print("Turning Right",robot.get_position())
print("Direction after right turn:", robot.direction)


robot.set_direction(45)
robot.move_forward(10)

print("After diagonal movement:", robot.get_position())
print("After setting direction and moving forward:", robot.get_position())
