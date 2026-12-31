"""Continuous three-sensor line follower and color logger for Robot 1."""
# robotictreehashset
from collections import Counter
from controller import Robot

robot = Robot()
time_step = int(robot.getBasicTimeStep())

line_names = ("line_left", "line_center", "line_right")
line_sensors = [robot.getDevice(name) for name in line_names]
for sensor in line_sensors:
    sensor.enable(time_step)

cube_camera = robot.getDevice("front_camera")
cube_camera.enable(time_step)

wheels = [robot.getDevice(name) for name in ("wheel1", "wheel2", "wheel3", "wheel4")]
for wheel in wheels:
    wheel.setPosition(float("inf"))
    wheel.setVelocity(0.0)

base_speed = 3.0
max_speed = 6.0
turn_gain = 2.8
last_error = 0.0

pickup_order = []
destination_order = []
last_pad_color = None
pickup_printed = False
destination_printed = False
last_cube_color = None
cube_missing_ticks = 0


def rgb_at(camera, x, y):
    image = camera.getImage()
    if image is None:
        return None
    width = camera.getWidth()
    return (camera.imageGetRed(image, width, x, y),
            camera.imageGetGreen(image, width, x, y),
            camera.imageGetBlue(image, width, x, y))


def classify(rgb):
    if rgb is None:
        return None
    red, green, blue = rgb
    high = max(rgb)
    low = min(rgb)
    if high < 135 or high - low < 55:
        return None
    if red > green * 1.35 and red > blue * 1.35:
        return "red"
    if green > red * 1.20 and green > blue * 1.20:
        return "green"
    if blue > red * 1.20 and blue > green * 1.10:
        return "blue"
    if red > 120 and green > 120 and blue < 115:
        return "yellow"
    return None


def camera_color(camera):
    width = camera.getWidth()
    height = camera.getHeight()
    # Vote over the center of the image so a cube still registers when it is
    # slightly off the optical center.
    colors = []
    for y in range(height * 2 // 5, height * 3 // 5, max(1, height // 24)):
        for x in range(width * 2 // 5, width * 3 // 5, max(1, width // 24)):
            color = classify(rgb_at(camera, x, y))
            if color is not None:
                colors.append(color)
    if not colors:
        return None
    color, count = Counter(colors).most_common(1)[0]
    return color if count >= 3 else None


def drive(right_speed, left_speed):
    right_speed = max(-max_speed, min(max_speed, right_speed))
    left_speed = max(-max_speed, min(max_speed, left_speed))
    for index, wheel in enumerate(wheels):
        wheel.setVelocity(right_speed if index in (0, 2) else left_speed)


while robot.step(time_step) != -1:
    # The pads are laid out along the route, so the center downward sensor sees
    # them in travel order. Split the stream into its first and last four colors.
    pad_color = classify(rgb_at(line_sensors[1], 0, 0))
    if pad_color is not None and pad_color != last_pad_color:
        if len(pickup_order) < 4:
            pickup_order.append(pad_color)
        elif len(destination_order) < 4:
            destination_order.append(pad_color)
        last_pad_color = pad_color
        print("Pad color detected:", pad_color)
        if len(pickup_order) == 4 and not pickup_printed:
            print("Pickup array:", pickup_order)
            pickup_printed = True
        if len(destination_order) == 4 and not destination_printed:
            print("Destination array:", destination_order)
            destination_printed = True
    elif pad_color is None:
        last_pad_color = None

    cube_color = camera_color(cube_camera)
    if cube_color is None:
        cube_missing_ticks += 1
        if cube_missing_ticks >= max(1, int(0.35 * 1000 / time_step)):
            last_cube_color = None
    else:
        cube_missing_ticks = 0
        if cube_color != last_cube_color:
            print("Cube color detected:", cube_color)
            last_cube_color = cube_color

    # Dark samples indicate the black route. Colored pads are excluded so they
    # don't pull the steering away from the tape while the robot reads them.
    darkness = []
    for sensor in line_sensors:
        sample = rgb_at(sensor, 0, 0)
        color = classify(sample)
        if color is not None or sample is None:
            darkness.append(0.0)
        else:
            brightness = sum(sample) / 3.0
            darkness.append(max(0.0, 190.0 - brightness))

    left_dark, center_dark, right_dark = darkness
    total_dark = left_dark + center_dark + right_dark
    if total_dark > 8.0:
        error = (right_dark - left_dark) / total_dark
        last_error = error
        correction = turn_gain * error
        drive(base_speed - correction, base_speed + correction)
    else:
        # Keep rolling and gently search in the direction last seen on the line.
        correction = turn_gain * last_error
        drive(base_speed * 0.75 - correction, base_speed * 0.75 + correction)
