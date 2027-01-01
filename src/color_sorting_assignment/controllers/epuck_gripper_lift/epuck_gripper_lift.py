#!/usr/bin/env python3
"""Keyboard-operated gripper and lift for the E-puck."""
from controller import Keyboard, Robot


robot = Robot()
time_step = int(robot.getBasicTimeStep())

lift_motor = robot.getDevice("e-puck lift motor")
lift_sensor = robot.getDevice("e-puck lift sensor")
left_gripper_motor = robot.getDevice("e-puck left gripper motor")
left_gripper_sensor = robot.getDevice("e-puck left gripper sensor")
right_gripper_motor = robot.getDevice("e-puck right gripper motor")
right_gripper_sensor = robot.getDevice("e-puck right gripper sensor")

for sensor in (lift_sensor, left_gripper_sensor, right_gripper_sensor):
    sensor.enable(time_step)

keyboard = Keyboard()
keyboard.enable(time_step)

LIFT_DOWN = 0.0
LIFT_UP = 0.08
GRIPPER_OPEN = 0.0
GRIPPER_CLOSED = 0.03
POSITION_TOLERANCE = 0.004

PREPARE_TIMEOUT_MS = 3000
GRIP_SETTLE_MS = 900
LIFT_TIMEOUT_MS = 3000
LOWER_TIMEOUT_MS = 3000
OPEN_TIMEOUT_MS = 1500

state = "idle"
state_elapsed_ms = 0
last_key = -1


def set_gripper(position):
    left_gripper_motor.setPosition(position)
    right_gripper_motor.setPosition(position)


def start_release():
    global state, state_elapsed_ms
    lift_motor.setPosition(LIFT_DOWN)
    state = "lowering"
    state_elapsed_ms = 0
    print("Lowering lift before opening gripper.", flush=True)


lift_motor.setPosition(LIFT_DOWN)
set_gripper(GRIPPER_OPEN)
print("E-puck gripper ready: G = grip and lift, R = lower and release.", flush=True)

while robot.step(time_step) != -1:
    key = keyboard.getKey()
    if key == -1:
        last_key = -1
    elif key != last_key:
        if key in (ord("G"), ord("g")) and state == "idle":
            lift_motor.setPosition(LIFT_DOWN)
            set_gripper(GRIPPER_OPEN)
            state = "preparing"
            state_elapsed_ms = 0
            print("Preparing gripper for pickup.", flush=True)
        elif key in (ord("R"), ord("r")):
            start_release()
        last_key = key

    state_elapsed_ms += time_step

    if state == "preparing":
        ready = (
            lift_sensor.getValue() <= POSITION_TOLERANCE
            and left_gripper_sensor.getValue() <= POSITION_TOLERANCE
            and right_gripper_sensor.getValue() <= POSITION_TOLERANCE
        )
        if ready:
            set_gripper(GRIPPER_CLOSED)
            state = "gripping"
            state_elapsed_ms = 0
            print("Closing gripper.", flush=True)
        elif state_elapsed_ms >= PREPARE_TIMEOUT_MS:
            state = "idle"
            print("Pickup cancelled: lift or gripper did not reach its ready position.",
                  flush=True)

    elif state == "gripping" and state_elapsed_ms >= GRIP_SETTLE_MS:
        lift_motor.setPosition(LIFT_UP)
        state = "lifting"
        state_elapsed_ms = 0
        print("Lifting.", flush=True)

    elif state == "lifting":
        if lift_sensor.getValue() >= LIFT_UP - POSITION_TOLERANCE:
            state = "holding"
            print("Lift complete. Press R to lower and release.", flush=True)
        elif state_elapsed_ms >= LIFT_TIMEOUT_MS:
            state = "holding"
            print("Lift timed out before reaching its target; press R to lower and release.",
                  flush=True)

    elif state == "lowering":
        if lift_sensor.getValue() <= POSITION_TOLERANCE:
            set_gripper(GRIPPER_OPEN)
            state = "opening"
            state_elapsed_ms = 0
            print("Opening gripper.", flush=True)
        elif state_elapsed_ms >= LOWER_TIMEOUT_MS:
            state = "idle"
            print("Release stopped: lift did not reach its lower position.",
                  flush=True)

    elif state == "opening":
        opened = (
            left_gripper_sensor.getValue() <= POSITION_TOLERANCE
            and right_gripper_sensor.getValue() <= POSITION_TOLERANCE
        )
        if opened:
            state = "idle"
            print("Gripper open. Ready for another pickup.", flush=True)
        elif state_elapsed_ms >= OPEN_TIMEOUT_MS:
            state = "idle"
            print("Gripper opening timed out.", flush=True)
