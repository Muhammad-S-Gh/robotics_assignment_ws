"""Follow the floor line, read floor pads, and report cube colors."""
# robotictreehashset
from collections import Counter
from controller import Robot

robot = Robot()
time_step = int(robot.getBasicTimeStep())

line_sensors = [robot.getDevice(name) for name in
                ("line_left", "line_center", "line_right")]
for sensor in line_sensors:
    sensor.enable(time_step)

pad_sensor = robot.getDevice("right_marker_sensor")
pad_sensor.enable(time_step)

cube_camera = robot.getDevice("front_camera")
cube_camera.enable(time_step)

wheels = [robot.getDevice(name) for name in ("wheel1", "wheel2", "wheel3", "wheel4")]
for wheel in wheels:
    wheel.setPosition(float("inf"))
    wheel.setVelocity(0.0)

base_speed = 2.2
max_speed = 4.5
turn_gain = 2.0
search_gain = 0.8
last_error = 0.0
lost_line_steps = 0
last_cube_color = None
cube_missing_steps = 0
pickup_array = []
destination_array = []
pad_count = 0
lap_count = 0
pad_candidate = None
pad_candidate_steps = 0
pad_active_color = None
pad_blank_steps = 0


def rgb_at(camera, x, y):
    image = camera.getImage()
    if image is None:
        return None
    width = camera.getWidth()
    return (camera.imageGetRed(image, width, x, y),
            camera.imageGetGreen(image, width, x, y),
            camera.imageGetBlue(image, width, x, y))


def color_name(rgb):
    if rgb is None:
        return None
    red, green, blue = rgb
    high = max(rgb)
    low = min(rgb)
    if high < 100 or high == 0 or (high - low) / high < 0.50:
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


def cube_color(camera):
    width = camera.getWidth()
    height = camera.getHeight()
    samples = []
    for y in range(height * 2 // 5, height * 3 // 5, max(1, height // 24)):
        for x in range(width * 2 // 5, width * 3 // 5, max(1, width // 24)):
            name = color_name(rgb_at(camera, x, y))
            if name is not None:
                samples.append(name)
    if not samples:
        return None
    name, count = Counter(samples).most_common(1)[0]
    return name if count >= 3 else None


def drive(right_speed, left_speed):
    right_speed = max(-max_speed, min(max_speed, right_speed))
    left_speed = max(-max_speed, min(max_speed, left_speed))
    for index, wheel in enumerate(wheels):
        wheel.setVelocity(right_speed if index in (0, 2) else left_speed)


while robot.step(time_step) != -1:
    # This side-facing downward camera reads the eight colored floor pads.
    # A stable color is recorded once; the sensor must see the floor again
    # before it can record the next pad.
    pad_color = color_name(rgb_at(pad_sensor, 0, 0))
    if pad_color is None:
        pad_candidate = None
        pad_candidate_steps = 0
        pad_blank_steps += 1
        if pad_blank_steps >= 2:
            pad_active_color = None
    else:
        pad_blank_steps = 0
        if pad_color == pad_candidate:
            pad_candidate_steps += 1
        else:
            pad_candidate = pad_color
            pad_candidate_steps = 1
        if pad_candidate_steps >= 3 and pad_active_color is None:
            pad_active_color = pad_color
            pad_count += 1
            if pad_count <= 4:
                pickup_array.append(pad_color)
                if len(pickup_array) == 4:
                    print("Pickup array:", pickup_array, flush=True)
            elif pad_count <= 8:
                destination_array.append(pad_color)
                if len(destination_array) == 4:
                    print("Destination array:", destination_array, flush=True)
            if pad_count == 8:
                lap_count += 1
                print("Pad pass complete; lap", lap_count, flush=True)
                pad_count = 0
                pickup_array = []
                destination_array = []

    seen_color = cube_color(cube_camera)
    if seen_color is None:
        cube_missing_steps += 1
        if cube_missing_steps >= max(1, int(0.35 * 1000 / time_step)):
            last_cube_color = None
    else:
        cube_missing_steps = 0
        if seen_color != last_cube_color:
            print("Cube color detected:", seen_color)
            last_cube_color = seen_color

    darkness = []
    for sensor in line_sensors:
        sample = rgb_at(sensor, 0, 0)
        brightness = 255.0 if sample is None else sum(sample) / 3.0
        darkness.append(max(0.0, 170.0 - brightness))

    left_dark, center_dark, right_dark = darkness
    total_dark = left_dark + center_dark + right_dark
    if total_dark > 12.0:
        # Positive error means the line is under the right sensor; turn right.
        error = (right_dark - left_dark) / total_dark
        last_error = error
        lost_line_steps = 0
        correction = turn_gain * error
        drive(base_speed - correction, base_speed + correction)
    else:
        lost_line_steps += 1
        # Keep rolling through small gaps and sweep toward the last line side.
        direction = 1.0 if last_error >= 0.0 else -1.0
        search = direction * search_gain
        if lost_line_steps > int(0.5 * 1000 / time_step):
            search *= 1.5
        drive(base_speed * 0.65 - search, base_speed * 0.65 + search)

