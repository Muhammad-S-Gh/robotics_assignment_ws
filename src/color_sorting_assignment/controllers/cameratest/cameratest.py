from enum import Enum, auto

import cv2
import numpy as np

from camera_perception import (
    color_name,
    camera_brightness,
    marker_turn_direction,
    process_cube_camera,
    process_line_image,
    rgb_at,
)
from controller import Robot
from pid import PID
from robot_motion import MecanumDrive


class ControlMode(Enum):
    DRIVE_TO_FIRST_MARKER = auto()
    LINE_FOLLOW = auto()
    TURN_90 = auto()


robot = Robot()
webots_step_ms = int(robot.getBasicTimeStep())

camera = robot.getDevice("front_camera")
camera.enable(webots_step_ms)
left_marker_sensor = robot.getDevice("left_marker_sensor")
right_marker_sensor = robot.getDevice("right_marker_sensor")
left_marker_sensor.enable(webots_step_ms)
right_marker_sensor.enable(webots_step_ms)
cube_camera = robot.getDevice("cube_camera")
cube_camera.enable(webots_step_ms)
front_distance = robot.getDevice("front_distance")
front_distance.enable(webots_step_ms)

# Match the arm and gripper device setup used by kuka.py.
arm = [
    robot.getDevice(name)
    for name in ("arm1", "arm2", "arm3", "arm4")
]
for motor, speed in zip(arm, (0.5, 0.5, 0.5, 1.0)):
    motor.setVelocity(speed)
fingers = [
    robot.getDevice("finger::left"),
    robot.getDevice("finger::right"),
]

BLACK_THRESHOLD = 54
MARKER_BLACK_THRESHOLD = 75
MARKER_SIDE_MARGIN = 12
CUBE_DEBUG_INTERVAL_MS = 500
CUBE_PICKUP_DISTANCE_M = 0.12
COLOR_TILES_PER_SEQUENCE = 4
COLOR_TILE_STABLE_STEPS = 3
COLOR_TILE_CLEAR_STEPS = 2

KP = 4
KI = 0.0
KD = 0.0
MAX_OMEGA = 10
FORWARD_SPEED = 0.1

TURN_ANGLE = np.pi / 2
TURN_OMEGA = 1.8
TURN_DURATION_MS = 4000
OPEN = 0.025
CLOSED = 0.005

pid = PID(KP, KI, KD)
motion = MecanumDrive(robot)
color_tile_matrix = [[], []]
pad_count = 0
pad_candidate = None
pad_candidate_steps = 0
pad_active_color = None
pad_blank_steps = 0
pickup_index = 0


def millis():
    return int(robot.getTime() * 1000)


def check_marker_turn():
    left_brightness = camera_brightness(left_marker_sensor)
    right_brightness = camera_brightness(right_marker_sensor)
    direction = marker_turn_direction(
        left_brightness,
        right_brightness,
        MARKER_BLACK_THRESHOLD,
        MARKER_SIDE_MARGIN,
    )
    markers_clear = (
        left_brightness is not None
        and right_brightness is not None
        and left_brightness > MARKER_BLACK_THRESHOLD
        and right_brightness > MARKER_BLACK_THRESHOLD
    )
    return left_brightness, right_brightness, direction, markers_clear


def drive_straight_for(duration_ms):
    start_time_ms = millis()
    step_count = 0
    print(
        f"[DRIVE] driving straight at {FORWARD_SPEED} m/s "
        f"for {duration_ms} ms",
        flush=True,
    )

    while millis() - start_time_ms < duration_ms:
        motion.drive(FORWARD_SPEED, 0.0, 0.0)
        if robot.step(webots_step_ms) == -1:
            motion.stop()
            print("[DRIVE] simulation stopped during straight drive.",
                  flush=True)
            return False
        step_count += 1

    motion.stop()
    print(
        f"[DRIVE] complete elapsed={millis() - start_time_ms} ms, "
        f"steps={step_count}; wheel commands stopped.",
        flush=True,
    )
    return True


def destination_color_for(cube_color):
    for pickup_color, destination_color in zip(
        color_tile_matrix[0],
        color_tile_matrix[1],
    ):
        if pickup_color == cube_color:
            return destination_color
    return None


def cube_pickup_target(cube_color, distance):
    if (
        len(color_tile_matrix[0]) != COLOR_TILES_PER_SEQUENCE
        or len(color_tile_matrix[1]) != COLOR_TILES_PER_SEQUENCE
        or pickup_index >= COLOR_TILES_PER_SEQUENCE
        or cube_color != color_tile_matrix[0][pickup_index]
        or not 0 < distance <= CUBE_PICKUP_DISTANCE_M
    ):
        return None

    return (
        color_tile_matrix[0][pickup_index],
        color_tile_matrix[1][pickup_index],
    )


def move_arm(angles, gripper, seconds):
    for motor, angle in zip(arm, angles):
        motor.setPosition(angle)
    for finger in fingers:
        finger.setPosition(gripper)

    for _ in range(int(seconds * 1000 / webots_step_ms)):
        if robot.step(webots_step_ms) == -1:
            return False
    return True


def grab_and_lift_cube(cube_color, destination_color):
    print(
        f"[ARM] Grabbing {cube_color} cube for {destination_color} destination.",
        flush=True,
    )
    motion.stop()
    sequence = (
        ([0, -1.5, -0.8, 1.5], OPEN, 3),
        ([0, -1.5, -0.8, 1.5], CLOSED, 2),
        ([0, -0.2, -0.8, 1.5], CLOSED, 3),
    )
    for angles, gripper, seconds in sequence:
        if not move_arm(angles, gripper, seconds):
            print("[ARM] Simulation stopped during cube pickup.", flush=True)
            return False

    print(
        f"[ARM] {cube_color} cube grasped and lifted; "
        f"destination is {destination_color}. Placement is not implemented yet.",
        flush=True,
    )
    return True


def update_color_tile_matrix(tile_color):
    global pad_count, pad_candidate, pad_candidate_steps
    global pad_active_color, pad_blank_steps

    if tile_color is None:
        pad_candidate = None
        pad_candidate_steps = 0
        pad_blank_steps += 1
        if pad_blank_steps >= COLOR_TILE_CLEAR_STEPS:
            pad_active_color = None
        return

    pad_blank_steps = 0
    if tile_color == pad_candidate:
        pad_candidate_steps += 1
    else:
        pad_candidate = tile_color
        pad_candidate_steps = 1

    if (
        pad_candidate_steps < COLOR_TILE_STABLE_STEPS
        or pad_active_color is not None
        or pad_count >= COLOR_TILES_PER_SEQUENCE * 2
    ):
        return

    pad_active_color = tile_color
    row_index = int(pad_count >= COLOR_TILES_PER_SEQUENCE)
    color_tile_matrix[row_index].append(tile_color)
    pad_count += 1
    print(
        f"[COLOR-TILES] row {row_index + 1}, "
        f"tile {len(color_tile_matrix[row_index])}: {tile_color}",
        flush=True,
    )

    if pad_count == COLOR_TILES_PER_SEQUENCE * 2:
        print(
            f"[COLOR-MATRIX] pickup={color_tile_matrix[0]} "
            f"destination={color_tile_matrix[1]}",
            flush=True,
        )
        plan = [
            f"{pickup} -> {destination}"
            for pickup, destination in zip(
                color_tile_matrix[0],
                color_tile_matrix[1],
            )
        ]
        print("[SORT-PLAN] " + " | ".join(plan), flush=True)


def drive_straight_until_marker():
    global marker_turn_armed

    left_brightness, right_brightness, direction, markers_clear = (
        check_marker_turn()
    )
    tile_color = color_name(rgb_at(right_marker_sensor, 0, 0))
    update_color_tile_matrix(tile_color)

    if markers_clear:
        marker_turn_armed = True
    if direction and marker_turn_armed:
        motion.stop()
        marker_turn_armed = False
        print(
            f"[STRAIGHT-TO-MARKER] black detected; "
            f"left={left_brightness}, right={right_brightness}, "
            f"turn direction={direction}",
            flush=True,
        )
        return direction

    motion.drive(FORWARD_SPEED, 0.0, 0.0)
    return 0


mode = ControlMode.LINE_FOLLOW
turn_direction = -1
marker_turn_armed = True
lost_since = None
last_marker_debug_ms = -1000
last_camera_debug_ms = -1000
last_cube_debug_ms = -1000

print(
    f"[START] basic time step={webots_step_ms} ms, "
    f"turn duration={TURN_DURATION_MS} ms, omega={TURN_OMEGA} rad/s",
    flush=True,
)
print(
    "[COLOR-TILES] scanning four pickup tiles, then four destination tiles.",
    flush=True,
)
# print("[ARM] Resetting to the open startup pose from kuka.py.", flush=True)
# if not move_arm([0, -0.5, -1.2, -1.44], OPEN, 3):
#     motion.stop()
#     cv2.destroyAllWindows()
#     raise RuntimeError("Simulation stopped while resetting the arm at startup.")

if TURN_DURATION_MS < webots_step_ms:
    print(
        "[START][WARNING] turn duration is shorter than one Webots step; "
        "the turn command may only run for one step.",
        flush=True,
    )

while robot.step(webots_step_ms) != -1:
    match mode:
        case ControlMode.DRIVE_TO_FIRST_MARKER:
            direction = drive_straight_until_marker()
            if direction:
                turn_direction = direction
                mode = ControlMode.TURN_90
            continue

        case ControlMode.TURN_90:
            # drive_straight_for(1000)
            if not motion.turn_90(
                robot,
                -turn_direction,
                TURN_OMEGA,
                TURN_DURATION_MS / 1000.0,
            ):
                break
            mode = ControlMode.LINE_FOLLOW
            pid.integral = 0.0
            pid.previous_error = 0.0
            lost_since = None
            continue

        case ControlMode.LINE_FOLLOW:
            image = camera.getImage()
            if image is None:
                now_ms = millis()
                if now_ms - last_camera_debug_ms >= 1000:
                    print("[CAMERA] front camera image unavailable.", flush=True)
                    last_camera_debug_ms = now_ms
                motion.stop()
                continue

            (
                left_brightness,
                right_brightness,
                marker_direction,
                markers_clear,
            ) = check_marker_turn()
            tile_color = color_name(rgb_at(right_marker_sensor, 0, 0))
            update_color_tile_matrix(tile_color)

            now_ms = millis()
            if now_ms - last_marker_debug_ms >= 1000:
                print(
                    f"[MARKER] left={left_brightness} "
                    f"right={right_brightness} direction={marker_direction} "
                    f"armed={marker_turn_armed}",
                    flush=True,
                )
                last_marker_debug_ms = now_ms

            cube_frame, cube_color = process_cube_camera(cube_camera)
            cube_distance = front_distance.getValue()
            destination_color = destination_color_for(cube_color)
            if now_ms - last_cube_debug_ms >= CUBE_DEBUG_INTERVAL_MS:
                color_label = cube_color if cube_color is not None else "not detected"
                destination_label = (
                    destination_color
                    if destination_color is not None else "not mapped"
                )
                print(
                    f"[CUBE] color={color_label}, "
                    f"destination={destination_label}, "
                    f"front distance={cube_distance:.3f} m",
                    flush=True,
                )
                last_cube_debug_ms = now_ms

            if marker_direction and marker_turn_armed:
                print(
                    f"[MARKER] detected turn direction={marker_direction}; "
                    f"left={left_brightness}, right={right_brightness}",
                    flush=True,
                )
                motion.stop()
                mode = ControlMode.TURN_90
                turn_direction = marker_direction
                marker_turn_armed = False
                continue
            if markers_clear:
                marker_turn_armed = True

            target = cube_pickup_target(cube_color, cube_distance)
            if target is not None:
                target_color, target_destination = target
                if not grab_and_lift_cube(target_color, target_destination):
                    break
                pickup_index += 1
                mode = ControlMode.DRIVE_TO_FIRST_MARKER
                continue

            result, error = process_line_image(
                camera,
                image,
                BLACK_THRESHOLD,
            )

            if error is not None:
                omega = pid.update(error)
                omega = np.clip(omega, -MAX_OMEGA, MAX_OMEGA)
                omega *= 3
                motion.drive(FORWARD_SPEED, 0.0, omega)
                lost_since = None
                cv2.putText(
                    result,
                    f"TRACKING | Error: {error:.2f} | Omega: {omega:.2f}",
                    (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 255, 0),
                    1,
                )
            else:
                # motion.stop()
                cv2.putText(
                    result,
                    "LINE LOST - STOPPED",
                    (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 0, 255),
                    2,
                )

            cv2.putText(
                result,
                f"Cube: {cube_color or 'not detected'} -> "
                f"{destination_color or 'not mapped'} | "
                f"Front distance: {cube_distance:.2f} m",
                (10, 48),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (255, 255, 0),
                1,
            )
            if cube_frame is not None:
                cv2.putText(
                    cube_frame,
                    f"Front distance: {cube_distance:.2f} m",
                    (10, 45),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (255, 255, 255),
                    1,
                )
                cv2.imshow("Cube Detection", cube_frame)
            cv2.imshow("Line Tracking", result)
            cv2.waitKey(1)

        case _:
            # motion.stop()
            raise RuntimeError(f"Unknown control mode: {mode!r}")

motion.stop()
cv2.destroyAllWindows()
