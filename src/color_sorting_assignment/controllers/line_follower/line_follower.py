"""Three-camera reflectance line follower for Robot 1."""
# robotictreehashset
from controller import Robot

robot = Robot()
time_step = int(robot.getBasicTimeStep())

sensor_names = ("line_left", "line_center", "line_right")
sensors = [robot.getDevice(name) for name in sensor_names]
for sensor in sensors:
    sensor.enable(time_step)

cube_color_sensor = robot.getDevice("cube_color_sensor")
cube_color_sensor.enable(time_step)
front_distance_sensor = robot.getDevice("front distance sensor")
front_distance_sensor.enable(time_step)

# All four youBot wheel joints share the same axis; matching signs drive forward.
motors = [robot.getDevice(name) for name in ("wheel1", "wheel2", "wheel3", "wheel4")]
for motor in motors:
    motor.setPosition(float("inf"))
    motor.setVelocity(0.0)

base_speed = 3.0
turn_gain = 2.0
last_error = 0.0
last_pad_colors = None


def brightness(camera):
    red, green, blue = rgb(camera)
    return (red + green + blue) / 3.0


def rgb(camera):
    image = camera.getImage()
    if image is None:
        return (255, 255, 255)
    return (camera.imageGetRed(image, 1, 0, 0),
            camera.imageGetGreen(image, 1, 0, 0),
            camera.imageGetBlue(image, 1, 0, 0))


def color_name(camera):
    red, green, blue = rgb(camera)
    if min(red, green, blue) > 180:
        return "none"
    if red > green * 1.35 and red > blue * 1.35:
        return "red"
    if green > red * 1.2 and green > blue * 1.2:
        return "green"
    if blue > red * 1.2 and blue > green * 1.1:
        return "blue"
    if red > 120 and green > 120 and blue < 110:
        return "yellow"
    return "unknown"


def drive(right_side_speed, left_side_speed):
    for index, motor in enumerate(motors):
        motor.setVelocity(right_side_speed if index in (0, 2) else left_side_speed)


while robot.step(time_step) != -1:
    # Report side pad colors and cube color as each camera passes over them.
    pad_colors = (color_name(sensors[0]), color_name(sensors[2]),
                  color_name(cube_color_sensor))
    if pad_colors != last_pad_colors and any(color != "none" for color in pad_colors):
        print("Ground colors (left, right, cube):", pad_colors)
        last_pad_colors = pad_colors

    # The floor image is mostly white, so even a narrow black line lowers the
    # average brightness of each 1x1 downward-facing camera pixel.
    raw = [brightness(sensor) for sensor in sensors]
    strength = [max(0.0, 235.0 - value) for value in raw]
    total = sum(strength)
    if total < 5.0:
        # Keep moving slowly while steering toward the last side that saw tape.
        correction = turn_gain * last_error
        drive(base_speed * 0.55 + correction, base_speed * 0.55 - correction)
        continue
    error = (strength[0] - strength[2]) / total
    last_error = error
    correction = turn_gain * error
    drive(base_speed + correction, base_speed - correction)
