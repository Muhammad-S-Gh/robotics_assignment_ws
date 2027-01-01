#!/usr/bin/env python3
"""Keep Robot 2 synchronized while the first Robot 1 milestone is tested."""
from controller import Robot

robot = Robot()
time_step = int(robot.getBasicTimeStep())
print("Robot 2 external controller connected; idle for this milestone")
while robot.step(time_step) != -1:
    pass
