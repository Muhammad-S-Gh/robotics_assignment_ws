"""Continuous three-camera PID line follower for Robot 1."""
from collections import Counter
from controller import Robot


robot = Robot()
time_step = int(robot.getBasicTimeStep())
dt = time_step / 1000.0

line_sensors = [robot.getDevice(name) for name in
                ("line_left", "line_center", "line_right")]
for sensor in line_sensors:
    sensor.enable(time_step)

pad_sensor = robot.getDevice("right_marker_sensor")
pad_sensor.enable(time_step)
cube_camera = robot.getDevice("front_camera")
cube_camera.enable(time_step)

<<<<<<< HEAD
debug_counter = 0
DEBUG_INTERVAL = 10  # Print every 10 simulation steps
=======
>>>>>>> 51c4a7e9d795ff8a6fe8e2df3f8a2604b342ead1
# The YouBot controller's wheel order is FL, FR, RL, RR. Increasing FL/RL
# and decreasing FR/RR turns the base right; the opposite turns it left.
wheels = [robot.getDevice(name) for name in
          ("wheel1", "wheel2", "wheel3", "wheel4")]
for wheel in wheels:
    wheel.setPosition(float("inf"))

forward_speed = 0.12
max_wheel_speed = 7.0
wheel_radius = 0.05
wheel_lever = 0.386
<<<<<<< HEAD
yaw_kp = 1.2
=======
yaw_kp = 0.55
>>>>>>> 51c4a7e9d795ff8a6fe8e2df3f8a2604b342ead1
yaw_kd = 0.005
last_error = 0.0
last_seen_direction = 1.0
lost_steps = 0
pickup_array = []
destination_array = []
pad_count = 0
pad_candidate = None
pad_candidate_steps = 0
pad_active_color = None
pad_blank_steps = 0
last_cube_color = None
cube_missing_steps = 0


def brightness(camera):
    image = camera.getImage()
    if image is None:
        return None
    width = camera.getWidth()
    x = width // 2
    y = camera.getHeight() // 2
    return (camera.imageGetRed(image, width, x, y) +
            camera.imageGetGreen(image, width, x, y) +
            camera.imageGetBlue(image, width, x, y)) / 3.0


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


def camera_cube_color(camera):
    width = camera.getWidth()
    height = camera.getHeight()
    colors = []
    for y in range(height * 2 // 5, height * 3 // 5, max(1, height // 12)):
        for x in range(width * 2 // 5, width * 3 // 5, max(1, width // 12)):
            name = color_name(rgb_at(camera, x, y))
            if name is not None:
                colors.append(name)
    if not colors:
        return None
    name, count = Counter(colors).most_common(1)[0]
    return name if count >= 3 else None


def drive(vx, vy, omega):
    # Inverse kinematics for the YouBot's four mecanum wheels.
    speeds = [
        (vx + vy + wheel_lever * omega) / wheel_radius,
        (vx - vy - wheel_lever * omega) / wheel_radius,
        (vx - vy + wheel_lever * omega) / wheel_radius,
        (vx + vy - wheel_lever * omega) / wheel_radius,
    ]
    peak = max(abs(speed) for speed in speeds)
    if peak > max_wheel_speed:
        scale = max_wheel_speed / peak
        speeds = [speed * scale for speed in speeds]
    for wheel, speed in zip(wheels, speeds):
        wheel.setVelocity(speed)


# Start moving immediately while the first camera frame becomes available.
drive(forward_speed, 0.0, 0.0)

while robot.step(time_step) != -1:
    # Update steering first on every simulation step, before color processing.
    line_strength = []
<<<<<<< HEAD
    # Read line sensors and preserve raw brightness values
    raw_brightness = []

    for sensor in line_sensors:
        level = brightness(sensor)
        raw_brightness.append(level)

    line_strength = [
        0.0 if level is None else max(0.0, 120.0 - level)
        for level in raw_brightness
    ]

    left, center, right = line_strength
    strength = left + center + right

    if strength >= 45.0:
        error = (right - left) / strength

        derivative = max(
            -10.0,
            min(10.0, (error - last_error) / dt)
        )

        omega = max(
            -0.8,
            min(0.8, yaw_kp * error + yaw_kd * derivative)
        )

        lateral_speed = max(
            -0.10,
            min(0.10, -0.08 * error)
        )

        drive(forward_speed, lateral_speed, omega)

        if abs(error) > 0.12:
            last_seen_direction = 1.0 if error > 0.0 else -1.0

        last_error = error
        lost_steps = 0

        status = "LINE DETECTED"

    else:
        lost_steps += 1

        search_turn = last_seen_direction * min(
            0.4, 0.2 + lost_steps * dt * 0.8
        )

        omega = search_turn
        lateral_speed = 0.0

        drive(0.10, lateral_speed, omega)

        error = 0.0
        status = "LINE LOST - SEARCHING"

    # Debug output
    debug_counter += 1

    if debug_counter >= DEBUG_INTERVAL:
        debug_counter = 0

        print(
            f"[{status}] "
            f"Brightness: L={raw_brightness[0]} "
            f"C={raw_brightness[1]} "
            f"R={raw_brightness[2]} | "
            f"Strength: L={left:.1f} "
            f"C={center:.1f} "
            f"R={right:.1f} | "
            f"Error={error:.3f} | "
            f"Omega={omega:.3f} | "
            f"VY={lateral_speed:.3f}",
            flush=True
        )
=======
    for sensor in line_sensors:
        level = brightness(sensor)
        line_strength.append(0.0 if level is None else max(0.0, 120.0 - level))

    left, center, right = line_strength
    strength = left + center + right

    if strength >= 45.0:
        error = (right - left) / strength
        derivative = max(-10.0, min(10.0, (error - last_error) / dt))
        omega = max(-0.8, min(0.8,
                              yaw_kp * error + yaw_kd * derivative))
        lateral_speed = max(-0.07, min(0.07, -0.055 * error))
        drive(forward_speed, lateral_speed, omega)
        if abs(error) > 0.12:
            last_seen_direction = 1.0 if error > 0.0 else -1.0
        last_error = error
        lost_steps = 0
    else:
        lost_steps += 1
        search_turn = last_seen_direction * min(
            0.9, 0.45 + lost_steps * dt * 1.5)
        # Stop forward travel at a sharp corner and pivot until a sensor sees
        # the next segment. This prevents driving past the turn while blind.
        drive(0.0, 0.0, search_turn)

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
            else:
                destination_array.append(pad_color)
                if len(destination_array) == 4:
                    print("Destination array:", destination_array, flush=True)
            if pad_count == 8:
                pad_count = 0
                pickup_array = []
                destination_array = []

    cube_color = camera_cube_color(cube_camera)
    if cube_color is None:
        cube_missing_steps += 1
        if cube_missing_steps >= max(1, int(0.35 / dt)):
            last_cube_color = None
    else:
        cube_missing_steps = 0
        if cube_color != last_cube_color:
            print("Cube color detected:", cube_color, flush=True)
            last_cube_color = cube_color
>>>>>>> 51c4a7e9d795ff8a6fe8e2df3f8a2604b342ead1

