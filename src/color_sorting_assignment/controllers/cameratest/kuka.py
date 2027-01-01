# Import Webots' Robot API so this script can control the KUKA youBot.
from controller import Robot

# Tune these values for the world: drive speed, stopping range, and gripper positions.
SPEED = 3.0
DISTANCE = 0.25
OPEN = 0.025
CLOSED = 0.005

# Create the robot connection and use its configured simulation time step.
robot = Robot()
timestep = int(robot.getBasicTimeStep())

# Fetch the four mecanum wheels and select velocity control.
wheels = [robot.getDevice(name) for name in ["wheel1", "wheel2", "wheel3", "wheel4"]]
for wheel in wheels:
    wheel.setPosition(float("inf"))
    wheel.setVelocity(0)

# Fetch the arm joints and set safe initial joint speeds.
arm = [robot.getDevice(name) for name in ["arm1", "arm2", "arm3", "arm4"]]
for motor, speed in zip(arm, [0.5, 0.5, 0.5, 1.0]):
    motor.setVelocity(speed)

# Fetch both gripper fingers by their device names.
fingers = [robot.getDevice("finger::left"), robot.getDevice("finger::right")]


def sensor(name):
    # Resolve and enable a distance sensor once before it is read.
    device = robot.getDevice(name)
    device.enable(timestep)
    return device


# Front/back/side sensors support wall following; low sensors help locate the box.
front = sensor("ds_front")
back = sensor("ds_back")
left = sensor("ds_left")
right = sensor("ds_right")
low_left = sensor("ds_low_left")
low_right = sensor("ds_low_right")


def drive(forward, side):
    # Mix forward and sideways commands into four wheel velocities.
    speeds = [forward + side, forward - side, forward - side, forward + side]
    for wheel, speed in zip(wheels, speeds):
        wheel.setVelocity(speed)


def go(forward, side, wall):
    # Keep moving in one direction until the selected wall sensor is within range.
    drive(forward, side)
    while robot.step(timestep) != -1 and wall.getValue() > DISTANCE:
        pass


def move_arm(angles, gripper, seconds):
    # Set joint and finger targets, then let Webots run for the requested duration.
    for motor, angle in zip(arm, angles):
        motor.setPosition(angle)
    for finger in fingers:
        finger.setPosition(gripper)
    for i in range(int(seconds * 1000 / timestep)):
        robot.step(timestep)


# Open and lower the arm before searching for the box.
move_arm([0, -0.5, -1.2, -1.44], OPEN, 3)
# The sign selects the direction to turn if the box is not yet visible.
side = -1

# Compare low sensors with the front reading to detect the box's left/right edges.
while robot.step(timestep) != -1:
    see_left = low_left.getValue() < front.getValue() - 0.15
    see_right = low_right.getValue() < front.getValue() - 0.15

    if see_left and see_right:
        if low_left.getValue() < 0.085:
            # Both edges are close enough; stop the approach loop to grasp the box.
            break
        # Keep driving forward while the box remains centered and not too close.
        drive(1.5, 0)
    elif see_left:
        # Correct sideways toward the box when only its left edge is detected.
        drive(0, 0.6)
    elif see_right:
        # Correct in the opposite direction when only its right edge is detected.
        drive(0, -0.6)
    else:
        # If the box is not visible, turn according to the nearby side-wall sensors.
        if right.getValue() < DISTANCE:
            side = 1
        if left.getValue() < DISTANCE:
            side = -1
        drive(0, 2 * side)

# Stop the base before moving the arm.
drive(0, 0)

# Close the gripper around the box and lift it clear of the floor.
move_arm([0, -0.5, -1.55, -0.75], OPEN, 3)
move_arm([0, -0.85, -1.55, -0.75], CLOSED, 2)
move_arm([0, -0.2, -0.9, -1.78], CLOSED, 3)

# Rotate the arm, place the box on the youBot, and open the gripper.
move_arm([2.949, -0.2, -0.9, -1.78], CLOSED, 7)
move_arm([2.949, -0.24, -1.03, -1.78], CLOSED, 2)
move_arm([2.949, -0.24, -1.03, -1.78], OPEN, 2)
move_arm([2.949, -0.05, -0.7, -1.78], OPEN, 2)
move_arm([0, -0.05, -0.7, -1.78], OPEN, 7)

# Approach the front wall, then travel around the room perimeter.
go(SPEED, 0, front)

# Repeat the four wall segments, using the sensor facing each current wall.
while robot.step(timestep) != -1:
    go(0, -SPEED, right)
    go(-SPEED, 0, back)
    go(0, SPEED, left)
    go(SPEED, 0, front)

