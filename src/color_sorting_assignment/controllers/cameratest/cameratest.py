from enum import Enum, auto

import cv2
import numpy as np

from camera_perception import (
    camera_brightness,
    marker_turn_direction,
    process_line_image,
)
from controller import Robot
from pid import PID
from robot_motion import MecanumDrive, millis


class ControlMode(Enum):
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

BLACK_THRESHOLD = 54
MARKER_BLACK_THRESHOLD = 75
MARKER_SIDE_MARGIN = 12

KP = 4
KI = 0.0
KD = 0.0
MAX_OMEGA = 10
FORWARD_SPEED = 0.1

TURN_ANGLE = np.pi / 2
TURN_OMEGA = 1.8
TURN_DURATION_MS = 3000
PRE_TURN_DRIVE_MS = 500

pid = PID(KP, KI, KD)
motion = MecanumDrive(robot)

mode = ControlMode.LINE_FOLLOW
turn_direction = -1
marker_turn_armed = True
lost_since = None
last_marker_debug_ms = -1000
last_camera_debug_ms = -1000

print(
    f"[START] basic time step={webots_step_ms} ms, "
    f"pre-turn drive={PRE_TURN_DRIVE_MS} ms, "
    f"turn duration={TURN_DURATION_MS} ms, omega={TURN_OMEGA} rad/s",
    flush=True,
)
if TURN_DURATION_MS < webots_step_ms:
    print(
        "[START][WARNING] turn duration is shorter than one Webots step; "
        "the turn command may only run for one step.",
        flush=True,
    )

while robot.step(webots_step_ms) != -1:
    match mode:
        case ControlMode.TURN_90:
            if not motion.drive_straight_for(
                robot,
                FORWARD_SPEED,
                PRE_TURN_DRIVE_MS,
            ):
                break
            if not motion.turn_90(
                robot,
                -turn_direction,
                TURN_OMEGA,
                TURN_DURATION_MS,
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
                now_ms = millis(robot)
                if now_ms - last_camera_debug_ms >= 1000:
                    print("[CAMERA] front camera image unavailable.", flush=True)
                    last_camera_debug_ms = now_ms
                motion.stop()
                continue

            left_brightness = camera_brightness(left_marker_sensor)
            right_brightness = camera_brightness(right_marker_sensor)
            marker_direction = marker_turn_direction(
                left_brightness,
                right_brightness,
                MARKER_BLACK_THRESHOLD,
                MARKER_SIDE_MARGIN,
            )
            now_ms = millis(robot)
            if now_ms - last_marker_debug_ms >= 1000:
                print(
                    f"[MARKER] left={left_brightness} "
                    f"right={right_brightness} direction={marker_direction} "
                    f"armed={marker_turn_armed}",
                    flush=True,
                )
                last_marker_debug_ms = now_ms

            markers_clear = (
                left_brightness is not None and
                right_brightness is not None and
                left_brightness > MARKER_BLACK_THRESHOLD and
                right_brightness > MARKER_BLACK_THRESHOLD
            )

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

            cv2.imshow("Line Tracking", result)
            cv2.waitKey(1)

        case _:
            # motion.stop()
            raise RuntimeError(f"Unknown control mode: {mode!r}")

motion.stop()
cv2.destroyAllWindows()
