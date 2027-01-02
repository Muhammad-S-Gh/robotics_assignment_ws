"""PID line follower and two-robot cube relay controller."""
from collections import Counter
from math import atan2, cos, hypot, pi, sin

import rclpy
from controller import Robot
from rclpy.node import Node
from std_msgs.msg import String

# Tracks the one-shot maneuver used before destination navigation.
drove = False
class RobotLink(Node):
    def __init__(self):
        super().__init__("line_follower")
        self.outgoing = self.create_publisher(
            String, "/sorting/robot1_to_robot2", 10)
        self.incoming_events = []
        self.create_subscription(
            String, "/sorting/robot2_to_robot1",
            self._receive, 10)

    def _receive(self, message):
        self.incoming_events.append(message.data)

    def send(self, event):
        message = String()
        message.data = event
        self.outgoing.publish(message)


def rgb_at(camera, x, y, image=None):
    if image is None:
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
    if high < 75 or high == 0:
        return None
    if red > green * 1.35 and red > blue * 1.35:
        return "red"
    if green > red * 1.2 and green > blue * 1.2:
        return "green"
    if blue > red * 1.2 and blue > green * 1.1:
        return "blue"
    if red > 120 and green > 120 and blue < 130:
        return "yellow"
    if high - low < 25:
        return None
    return None


def camera_color(camera):
    image = camera.getImage()
    if image is None:
        return None
    width = camera.getWidth()
    height = camera.getHeight()
    colors = []
    for y in range(height // 3, height * 2 // 3, max(1, height // 8)):
        for x in range(width // 3, width * 2 // 3, max(1, width // 8)):
            name = color_name(rgb_at(camera, x, y, image))
            if name is not None:
                colors.append(name)
    if not colors:
        return None
    color, count = Counter(colors).most_common(1)[0]
    return color if count >= 3 else None


def camera_cube_color(camera):
    image = camera.getImage()
    if image is None:
        return None
    width = camera.getWidth()
    height = camera.getHeight()
    colors = []
    for y in range(height // 2, height * 17 // 20,
                   max(1, height // 32)):
        for x in range(width * 2 // 5, width * 3 // 5,
                       max(1, width // 24)):
            name = color_name(rgb_at(camera, x, y, image))
            if name is not None:
                colors.append(name)
    if not colors:
        return None
    color, count = Counter(colors).most_common(1)[0]
    return color if count >= 3 else None


robot = Robot()
time_step = int(robot.getBasicTimeStep())
dt = time_step / 1000.0

line_sensors = [robot.getDevice(name) for name in
                ("line_left", "line_center", "line_right")]
for sensor in line_sensors:
    sensor.enable(time_step)

left_marker_camera = robot.getDevice("left_marker_sensor")
right_marker_camera = robot.getDevice("right_marker_sensor")
for camera in (left_marker_camera, right_marker_camera):
    camera.enable(time_step)

cube_camera = robot.getDevice("front_camera")
cube_camera.enable(time_step)
mission_gps = robot.getDevice("mission_gps")
mission_gps.enable(time_step)
mission_imu = robot.getDevice("mission_imu")
mission_imu.enable(time_step)

wheels = [robot.getDevice(name) for name in
          ("wheel1", "wheel2", "wheel3", "wheel4")]
for wheel in wheels:
    wheel.setPosition(float("inf"))
lift_motor = robot.getDevice("lift_motor")
left_gripper = robot.getDevice("left_gripper_motor")
right_gripper = robot.getDevice("right_gripper_motor")
left_gripper_position = robot.getDevice("left_gripper_position")
right_gripper_position = robot.getDevice("right_gripper_position")
left_gripper_position.enable(time_step)
right_gripper_position.enable(time_step)
lift_position = robot.getDevice("lift_position")
lift_position.enable(time_step)
left_gripper.setPosition(0.0)
right_gripper.setPosition(0.0)
lift_motor.setPosition(0.0)

rclpy.init()
link = RobotLink()

# Differential-drive geometry and line-following controller tuning.
forward_speed = 0.18
max_wheel_speed = 8.5
wheel_radius = 0.075
half_track = 0.205
yaw_kp = 1.6
yaw_ki = 0.03
yaw_kd = 0.025
line_light_level = 420.0
line_dark_level = 100.0
line_min_strength = 0.32
last_error = 0.0
integral_error = 0.0
filtered_derivative = 0.0
last_seen_direction = 1.0
lost_steps = 0
recovery_attempts = 0

# Ordered pickup/delivery queues and pad-detection debounce state.
pickup_array = []
destination_array = []
pickup_index = 0
delivery_index = 0
pickup_retry_after = 0.0
pad_candidate = None
pad_candidate_steps = 0
pad_active = False
pad_clear_steps = 0

# Current mission, carried-cube, and line-recovery bookkeeping.
carried_color = None
awaiting_relay_color = None
relay_ready = False
robot2_at_west = False
handoff_pending = False
mission_state = "follow"
state_started = robot.getTime()
candidate_cube = None
pickup_attempts = 0
candidate_color_confirmed = False
resume_yaw = 0.0
line_reacquire_yaw = 0.0
line_acquired_steps = 0
line_reacquire_turn_left = False
line_reacquire_min_distance = 0.0
line_reacquire_start = (0.0, 0.0)
last_handoff_retry = 0.0
interaction_retry_after = 0.0
last_status_report = 0.0

# Robot 2's reference pose and the X offsets used for transfers.
robot2_x = 0.75
robot2_y = 0.0
gripper_forward_offset = 0.475
robot2_east_handoff_offset = 0.69
robot2_west_retrieval_offset = -0.69

# Known world coordinates for floor pickups and destination pads.
destination_pad_locations = {
    "yellow": (-2.5, 1.25),
    "red": (-3.0, 1.25),
    "green": (-3.5, 1.25),
    "blue": (-4.0, 1.25),
}
cube_locations = {
    "blue": (4.1, 1.575),
    "green": (3.42, -2.2),
    "red": (2.0, -1.8),
    "yellow": (2.45, 0.5),
}


def drive(linear_speed, omega):
    left_speed = (linear_speed - half_track * omega) / wheel_radius
    right_speed = (linear_speed + half_track * omega) / wheel_radius
    speeds = [left_speed, right_speed, left_speed, right_speed]
    peak = max(abs(speed) for speed in speeds)
    if peak > max_wheel_speed:
        scale = max_wheel_speed / peak
        speeds = [speed * scale for speed in speeds]
    for wheel, speed in zip(wheels, speeds):
        wheel.setVelocity(speed)


def set_state(new_state):
    global mission_state, state_started
    if new_state != mission_state:
        print(
            "STATE", mission_state, "->", new_state,
            "t=", round(robot.getTime(), 1),
            "pose=", tuple(round(value, 2)
                           for value in mission_gps.getValues()[:2]),
            flush=True)
    mission_state = new_state
    state_started = robot.getTime()


def drive_to_pose(
        target_x, target_y, target_yaw, gps_values, current_yaw,
        position_tolerance=0.07, minimum_speed=0.06,
        heading_tolerance=0.08):
    dx = target_x - gps_values[0]
    dy = target_y - gps_values[1]
    distance = hypot(dx, dy)
    if distance > position_tolerance:
        desired_yaw = atan2(dy, dx)
    else:
        desired_yaw = target_yaw
    heading_error = atan2(
        sin(desired_yaw - current_yaw),
        cos(desired_yaw - current_yaw))
    if distance <= position_tolerance:
        if abs(heading_error) <= heading_tolerance:
            drive(0.0, 0.0)
            return True
        drive(0.0, max(-0.45, min(0.45, heading_error * 1.2)))
        return False
    if abs(heading_error) > 0.22:
        drive(0.0, max(-0.45, min(0.45, heading_error * 1.2)))
    else:
        speed = min(0.14, max(minimum_speed, distance * 0.65))
        drive(speed, max(-0.22, min(0.22, heading_error * 0.9)))
    return False


def drive_to_transfer_x(target_x, target_yaw, gps_values, current_yaw):
    dx = target_x - gps_values[0]
    heading_error = atan2(
        sin(target_yaw - current_yaw),
        cos(target_yaw - current_yaw))
    if abs(dx) > 0.005:
        if abs(heading_error) > 0.08:
            drive(0.0, max(-0.45, min(0.45, heading_error * 1.2)))
        else:
            speed = min(0.10, max(0.02, abs(dx) * 0.65))
            direction = 1.0 if dx * cos(target_yaw) > 0 else -1.0
            drive(direction * speed, 0.0)
        return False
    if abs(heading_error) > 0.08:
        drive(0.0, max(-0.45, min(0.45, heading_error * 1.2)))
        return False
    drive(0.0, 0.0)
    return True


def begin_retrieval_grasp():
    lift_motor.setPosition(0.29)
    left_gripper.setPosition(0.0)
    right_gripper.setPosition(0.0)
    set_state("align_for_retrieve")


def begin_line_recovery(
        target_yaw, turn_left=False, minimum_distance=0.0):
    global line_reacquire_yaw, line_acquired_steps
    global line_reacquire_turn_left
    global line_reacquire_min_distance, line_reacquire_start
    line_reacquire_yaw = target_yaw
    line_acquired_steps = 0
    line_reacquire_turn_left = turn_left
    line_reacquire_min_distance = minimum_distance
    position = mission_gps.getValues()
    line_reacquire_start = (position[0], position[1])
    set_state("back_to_line")


def read_pad_sequence(color):
    global pad_candidate, pad_candidate_steps, pad_active, pad_clear_steps
    if color is None:
        pad_candidate = None
        pad_candidate_steps = 0
        pad_clear_steps += 1
        if pad_clear_steps >= 4:
            pad_active = False
        return
    pad_clear_steps = 0
    if color == pad_candidate:
        pad_candidate_steps += 1
    else:
        pad_candidate = color
        pad_candidate_steps = 1
    if pad_candidate_steps < 4 or pad_active:
        return
    pad_active = True
    if len(pickup_array) < 4:
        pickup_array.append(color)
        print("Pickup array:", pickup_array, flush=True)
    elif len(destination_array) < 4:
        destination_array.append(color)
        print("Destination array:", destination_array, flush=True)


# The mission requirement token is preserved here: robotictreehashset.
drive(forward_speed, 0.0)
while robot.step(time_step) != -1:
    rclpy.spin_once(link, timeout_sec=0.0)
    now = robot.getTime()
    if (awaiting_relay_color is not None and not relay_ready and
            now - last_handoff_retry >= 1.0):
        link.send(f"HANDOFF:{awaiting_relay_color}")
        last_handoff_retry = now
    while link.incoming_events:
        event = link.incoming_events.pop(0)
        if event == "READY:EAST":
            robot2_x = 0.75
            robot2_at_west = False
        elif event == "READY:WEST":
            robot2_x = -0.75
            robot2_at_west = True
        elif event.startswith("READY:") and event.endswith(":WEST"):
            ready_color = event.split(":")[1]
            if ready_color == carried_color or ready_color == awaiting_relay_color:
                robot2_x = -0.75
                robot2_at_west = True
                if ready_color == awaiting_relay_color:
                    relay_ready = True
        elif event.startswith("ERROR:"):
            print("Robot 2 relay error:", event, flush=True)

    marker_right_color = camera_color(right_marker_camera)
    read_pad_sequence(marker_right_color)

    line_values = [sensor.getValue() for sensor in line_sensors]
    line_strength = [
        max(0.0, min(
            1.0,
            (line_light_level - value) /
            (line_light_level - line_dark_level)))
        for value in line_values
    ]
    left, center, right = line_strength
    strength = left + center + right
    contrast = max(line_strength) - min(line_strength)
    if center >= line_min_strength and contrast < 0.12:
        error = 0.0
    elif max(line_strength) >= line_min_strength and contrast >= 0.12:
        error = (left - right) / strength
    else:
        error = None

    cube_color = camera_cube_color(cube_camera)
    gps_values = mission_gps.getValues()
    current_yaw = mission_imu.getRollPitchYaw()[2]
    near_robot2 = (
        hypot(gps_values[0] - robot2_x, gps_values[1] - robot2_y) < 1.5)
    if now - last_status_report >= 10.0:
        print(
            "STATUS", round(now, 1), mission_state,
            tuple(round(value, 2) for value in gps_values[:2]),
            "carry=", carried_color, "await=", awaiting_relay_color,
            "ready=", relay_ready, "west=", robot2_at_west,
            "near=", near_robot2, "line=", error, flush=True)
        last_status_report = now

    # Follow the floor line, or choose the next mission action when near a task.
    if mission_state == "follow":
        if (handoff_pending and carried_color is not None and
                near_robot2 and
                now >= interaction_retry_after):
            drive(0.0, 0.0)
            resume_yaw = current_yaw
            lift_motor.setPosition(0.32)
            set_state("raise_before_handoff")
        elif (awaiting_relay_color is not None and relay_ready and
              near_robot2 and
              now >= interaction_retry_after):
            drive(0.0, 0.0)
            resume_yaw = current_yaw
            set_state("approach_retrieve")
        elif (carried_color is None and awaiting_relay_color is None and
              pickup_index < len(pickup_array) and
              now >= pickup_retry_after and
              hypot(
                  gps_values[0] -
                  cube_locations[pickup_array[pickup_index]][0],
                  gps_values[1] -
                  cube_locations[pickup_array[pickup_index]][1]) < 0.65):
            candidate_cube = pickup_array[pickup_index]
            pickup_attempts = 0
            candidate_color_confirmed = False
            resume_yaw = current_yaw
            set_state("orient_to_cube")
        elif (carried_color is not None and not handoff_pending and
              awaiting_relay_color is None and destination_array and
              delivery_index < len(destination_array) and
              hypot(
                  gps_values[0] -
                  destination_pad_locations[
                      destination_array[delivery_index]][0],
                  gps_values[1] -
                  destination_pad_locations[
                      destination_array[delivery_index]][1]) < 2.3):
            resume_yaw = current_yaw
            set_state("navigate_to_destination")
        elif error is not None:
            error = max(-1.0, min(1.0, error))
            integral_error = max(-0.75, min(
                0.75, integral_error + error * dt))
            derivative = (error - last_error) / dt
            filtered_derivative = (
                0.75 * filtered_derivative + 0.25 * derivative)
            omega = max(-1.1, min(
                1.1, yaw_kp * error + yaw_ki * integral_error +
                yaw_kd * filtered_derivative))
            speed = max(0.12, forward_speed * (
                1.0 - 0.5 * min(1.0, abs(error))))
            drive(speed, omega)
            if abs(error) > 0.12:
                last_seen_direction = 1.0 if error > 0.0 else -1.0
            last_error = error
            lost_steps = 0
            recovery_attempts = 0
        else:
            lost_steps += 1
            integral_error = 0.0
            filtered_derivative = 0.0
            search_turn = last_seen_direction * min(
                0.85, 0.45 + lost_steps * dt)
            if lost_steps * dt >= 1 and recovery_attempts == 0:
                recovery_attempts = 1
                drive(-0.16, -last_seen_direction * 0.18)
                set_state("recover_reverse")
            else:
                drive(0.0, search_turn)

    # Back up briefly after losing the line so the sensors can find it again.
    elif mission_state == "recover_reverse":
        drive(-0.16, -last_seen_direction * 0.18)
        if now - state_started >= 0.70:
            lost_steps = 0
            set_state("follow")

    # Reverse until the line sensors detect the track near the recovery point.
    elif mission_state == "back_to_line":
        distance_backed = hypot(
            gps_values[0] - line_reacquire_start[0],
            gps_values[1] - line_reacquire_start[1])
        if now - state_started < 0.25:
            drive(-0.14, 0.0)
            line_acquired_steps = 0
        elif (distance_backed >= line_reacquire_min_distance and
              error is not None):
            line_acquired_steps += 1
            drive(-0.14, 0.0)
            if line_acquired_steps >= 3:
                drive(0.0, 0.0)
                set_state("align_to_line")
        else:
            line_acquired_steps = 0
            if now - state_started >= 18.0:
                print("Line reacquisition failed after backing up",
                      flush=True)
                set_state("follow")
            else:
                drive(-0.14, 0.0)

    # Restore the saved track heading after backing across the line.
    elif mission_state == "align_to_line":
        if line_reacquire_turn_left:
            heading_error = (
                line_reacquire_yaw - current_yaw) % (2.0 * pi)
        else:
            heading_error = atan2(
                sin(line_reacquire_yaw - current_yaw),
                cos(line_reacquire_yaw - current_yaw))
        if abs(heading_error) < 0.08:
            drive(0.0, 0.0)
            last_error = 0.0
            integral_error = 0.0
            filtered_derivative = 0.0
            lost_steps = 0
            recovery_attempts = 0
            print("Line reacquired; resuming track", flush=True)
            set_state("follow")
        else:
            drive(0.0, max(-0.55, min(0.55, heading_error * 1.5)))

    # Rotate toward the currently selected floor cube.
    elif mission_state == "orient_to_cube":
        target_x, target_y = cube_locations[candidate_cube]
        target_yaw = atan2(
            target_y - gps_values[1], target_x - gps_values[0])
        heading_error = atan2(
            sin(target_yaw - current_yaw),
            cos(target_yaw - current_yaw))
        if abs(heading_error) < 0.02:
            drive(0.0, 0.0)
            set_state("approach_cube")
        else:
            drive(0.0, max(-0.65, min(0.65, heading_error * 1.5)))

    # Drive to pickup standoff, confirm the cube color, then begin gripping.
    elif mission_state == "approach_cube":
        target_x, target_y = cube_locations[candidate_cube]
        target_distance = hypot(
            gps_values[0] - target_x, gps_values[1] - target_y)
        target_yaw = atan2(
            target_y - gps_values[1], target_x - gps_values[0])
        heading_error = atan2(
            sin(target_yaw - current_yaw),
            cos(target_yaw - current_yaw))
        if cube_color == candidate_cube and target_distance < 0.8:
            candidate_color_confirmed = True
        standoff = 0.48 if pickup_attempts == 0 else 0.46
        if now - state_started >= 8.0 or target_distance > 0.8:
            drive(0.0, 0.0)
            candidate_cube = None
            set_state("follow")
        elif abs(heading_error) > 0.02:
            drive(0.0, max(-0.45, min(0.45, heading_error * 1.5)))
        elif target_distance > standoff:
            drive(0.08, 0.0)
        elif candidate_color_confirmed or now - state_started >= 1.0:
            drive(0.0, 0.0)
            lift_motor.setPosition(-0.08)
            set_state("lower_for_pickup")
        else:
            drive(0.0, max(-0.20, min(0.20, heading_error * 1.5)))

    # Lower the gripper to floor level and command both jaws to close.
    elif mission_state == "lower_for_pickup":
        drive(0.0, 0.0)
        if lift_position.getValue() <= -0.07:
            left_gripper.setPosition(0.185)
            right_gripper.setPosition(0.185)
            set_state("grasp_floor_cube")

    # Allow the jaws to close and verify that the floor cube is held.
    elif mission_state == "grasp_floor_cube":
        drive(0.0, 0.0)
        if now - state_started >= 5.0:
            left_grip = left_gripper_position.getValue()
            right_grip = right_gripper_position.getValue()
            if abs(left_grip) < 0.18 and abs(right_grip) < 0.18:
                lift_motor.setPosition(0.12)
                set_state("raise_floor_cube")
            elif pickup_attempts == 0:
                pickup_attempts = 1
                left_gripper.setPosition(0.0)
                right_gripper.setPosition(0.0)
                set_state("back_off_pickup")
            else:
                print("Pickup failed:", candidate_cube, flush=True)
                pickup_retry_after = now + 8.0
                candidate_cube = None
                candidate_color_confirmed = False
                set_state("follow")

    # Reposition slightly before retrying a failed floor pickup.
    elif mission_state == "back_off_pickup":
        drive(-0.10, 0.0)
        if now - state_started >= 1.4:
            drive(0.0, 0.0)
            set_state("approach_cube")

    # Lift a confirmed floor pickup and resume line following.
    elif mission_state == "raise_floor_cube":
        drive(0.0, 0.0)
        if lift_position.getValue() >= 0.10:
            carried_color = candidate_cube
            handoff_pending = True
            candidate_cube = None
            candidate_color_confirmed = False
            pickup_index += 1
            print("Picked up:", carried_color, flush=True)
            pickup_attempts = 0
            begin_line_recovery(resume_yaw)

    # Raise the carried cube to the height needed for Robot 2's tray.
    elif mission_state == "raise_before_handoff":
        drive(0.0, 0.0)
        if lift_position.getValue() >= 0.30:
            set_state("approach_handoff")

    # Notify Robot 2 after the handoff release interval.
    elif mission_state == "release_to_robot2":
        drive(0.0, 0.0)
        if now - state_started >= 0.8:
            awaiting_relay_color = carried_color
            link.send(f"HANDOFF:{carried_color}")
            last_handoff_retry = now
            print("Placed on Robot 2 platform:", carried_color, flush=True)
            carried_color = None
            handoff_pending = False
            relay_ready = False
            interaction_retry_after = now + 10.0
            begin_line_recovery(resume_yaw, minimum_distance=0.9)

    # Lower the lift to the retrieval height before closing the jaws.
    elif mission_state == "align_for_retrieve":
        drive(0.0, 0.0)
        if lift_position.getValue() >= 0.28:
            left_gripper.setPosition(0.185)
            right_gripper.setPosition(0.185)
            set_state("grasp_from_robot2")

    # Close around Robot 2's cube and verify both gripper sensors.
    elif mission_state == "grasp_from_robot2":
        drive(0.0, 0.0)
        if now - state_started >= 5.0:
            left_grip = left_gripper_position.getValue()
            right_grip = right_gripper_position.getValue()
            if (0.005 < abs(left_grip) < 0.18 and
                    0.005 < abs(right_grip) < 0.18):
                carried_color = awaiting_relay_color
                awaiting_relay_color = None
                relay_ready = False
                handoff_pending = False
                lift_motor.setPosition(0.40)
                print(
                    "Relay cube gripped:",
                    (round(left_grip, 3), round(right_grip, 3)),
                    flush=True)
                set_state("raise_retrieved_cube")
            else:
                print(
                    "Relay pickup failed:", awaiting_relay_color,
                    "jaw=", (round(left_grip, 3), round(right_grip, 3)),
                    "front_camera=", cube_color,
                    flush=True)
                left_gripper.setPosition(0.0)
                right_gripper.setPosition(0.0)
                interaction_retry_after = now + 3.0
                set_state("follow")

    # Raise a confirmed relay pickup and signal Robot 2 to return.
    elif mission_state == "raise_retrieved_cube":
        drive(0.0, 0.0)
        if lift_position.getValue() >= 0.38:
            link.send("RETURN")
            print("Retrieved from Robot 2:", carried_color, flush=True)
            interaction_retry_after = now + 10.0
            begin_line_recovery(resume_yaw, minimum_distance=0.9)

    # Move to Robot 2's handoff position and open the gripper.
    elif mission_state == "approach_handoff":
        target_x = robot2_x + robot2_east_handoff_offset
        if drive_to_transfer_x(target_x, pi, gps_values, current_yaw):
            left_gripper.setPosition(0.0)
            right_gripper.setPosition(0.0)
            set_state("release_to_robot2")

    # Move to Robot 2's retrieval position and start the grasp sequence.
    elif mission_state == "approach_retrieve":
        target_x = robot2_x + robot2_west_retrieval_offset
        if drive_to_transfer_x(target_x, 0.0, gps_values, current_yaw):
            begin_retrieval_grasp()

    # Navigate to the selected destination pad while carrying a cube.
    elif mission_state == "navigate_to_destination":
        drive(-2, 90)
        if now - state_started >= 1.2 and not drove: 
            drive(2, 0)
        if now - state_started >= 4:
            drive(0,0)       
            drove = True 
        if delivery_index >= len(destination_array) :
            print("No destination sequence entry for delivery",
                  delivery_index + 1, flush=True)
            set_state("follow")
            continue
        if drove:
            destination_color = destination_array[delivery_index]
            target_x, target_y = destination_pad_locations[destination_color]
            robot_x = target_x
            robot_y = target_y + gripper_forward_offset
            if drive_to_pose(
                    robot_x, robot_y, -pi / 2.0,
                    gps_values, current_yaw):
                lift_motor.setPosition(-0.08)
                drove=False
                set_state("lower_for_dropoff")

    # Lower the lift to the pad and release the delivered cube.
    elif mission_state == "lower_for_dropoff":
        drive(0.0, 0.0)
        if lift_position.getValue() <= -0.07:
            left_gripper.setPosition(0.0)
            right_gripper.setPosition(0.0)
            set_state("release_at_destination")

    # Let the cube settle, then advance to the next delivery.
    elif mission_state == "release_at_destination":
        drive(0.0, 0.0)
        if now - state_started >= 0.8:
            delivery_index += 1
            print("Delivered", carried_color, "to",
                  destination_array[delivery_index - 1], flush=True)
            carried_color = None
            lift_motor.setPosition(0.12)
            set_state("raise_after_dropoff")

    # Raise the empty gripper clear of the pad.
    elif mission_state == "raise_after_dropoff":
        drive(0.0, 0.0)
        if lift_position.getValue() >= 0.10:
            set_state("back_from_destination")

    # Back away from the destination before returning to the track.
    elif mission_state == "back_from_destination":
        drive(-3,0)
        if now - state_started >= 1:
            drive(-2, 90)
        if now - state_started >= 2.5:
            drive(2, 0)
        if now - state_started >= 4:
            drive(0,0)
            set_state("return_to_track")

    # Return to the track waypoint and reset line-follow controller history.
    elif mission_state == "return_to_track":
        if drive_to_pose(
                0, 1.6, 0.0, gps_values, current_yaw,
                position_tolerance=0.12, minimum_speed=0.05):
            last_error = 0.0
            integral_error = 0.0
            filtered_derivative = 0.0
            lost_steps = 0
            recovery_attempts = 0
            set_state("follow")

link.destroy_node()
rclpy.shutdown()
