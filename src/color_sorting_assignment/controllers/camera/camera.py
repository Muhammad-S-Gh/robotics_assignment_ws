from controller import Robot

robot = Robot()
timestep = int(robot.getBasicTimeStep())

# Wheel configuration
wheel_names = ["wheel1", "wheel2", "wheel3", "wheel4"]
wheels = [robot.getDevice(name) for name in wheel_names]

for wheel in wheels:
    wheel.setPosition(float('inf'))
    wheel.setVelocity(0.0)

# Robot parameters
WHEEL_RADIUS = 0.05
K = 0.386

# Rotation settings
OMEGA = 1.0          # rad/s
ROTATION_ANGLE = 1.5708  # 90 degrees

# Approximate rotation duration
ROTATION_TIME = ROTATION_ANGLE / OMEGA

# Wheel speeds for counterclockwise rotation
wheel_speed = K * OMEGA / WHEEL_RADIUS

speeds = [
    -wheel_speed,
     wheel_speed,
    -wheel_speed,
     wheel_speed
]

# Start rotation