#!/usr/bin/env python3
"""Move Robot 2's tray across the platform for each cube relay."""
from math import pi

import rclpy
from controller import Robot
from rclpy.node import Node
from std_msgs.msg import String


class RelayLink(Node):
    def __init__(self):
        super().__init__("robot2_relay")
        self.outgoing = self.create_publisher(
            String, "/sorting/robot2_to_robot1", 10)
        self.commands = []
        self.create_subscription(
            String, "/sorting/robot1_to_robot2",
            self._receive, 10)

    def _receive(self, message):
        self.commands.append(message.data)

    def send(self, event):
        message = String()
        message.data = event
        self.outgoing.publish(message)


robot = Robot()
time_step = int(robot.getBasicTimeStep())
wheels = [robot.getDevice(name) for name in
          ("wheel1", "wheel2", "wheel3", "wheel4")]
for wheel in wheels:
    wheel.setPosition(float("inf"))
encoders = [robot.getDevice(name) for name in
            ("wheel1_encoder", "wheel2_encoder",
             "wheel3_encoder", "wheel4_encoder")]
for encoder in encoders:
    encoder.enable(time_step)
fence_sensor = robot.getDevice("front_fence_sensor")
fence_sensor.enable(time_step)
line_sensors = [robot.getDevice(name) for name in
                ("line_left", "line_center", "line_right")]
for sensor in line_sensors:
    sensor.enable(time_step)

rclpy.init()
link = RelayLink()
wheel_radius = 0.075
half_track = 0.205
transfer_speed = 0.10
turn_speed = 0.45
turn_angle = pi * 300.0 / 180.0
fence_detection_level = 650.0
fence_backoff_distance = 0.2
line_light_level = 420.0
line_dark_level = 100.0
line_min_strength = 0.32
line_kp = 0.8
line_ki = 0.02
line_kd = 0.015
line_last_error = 0.0
line_integral_error = 0.0
last_line_direction = 1.0
side = "EAST"
state = "idle"
active_color = None
turn_start_encoders = [0.0] * len(encoders)
status_timer = 0


def encoder_values():
    return [encoder.getValue() for encoder in encoders]


def drive(linear_speed, angular_speed):
    left_speed = (
        linear_speed - half_track * angular_speed) / wheel_radius
    right_speed = (
        linear_speed + half_track * angular_speed) / wheel_radius
    for wheel, speed in zip(
            wheels, (left_speed, right_speed, left_speed, right_speed)):
        wheel.setVelocity(speed)


def drive_x(speed):
    drive(speed, 0.0)


def drive_rotation(angular_speed):
    drive(0.0, angular_speed)


def read_line_error():
    strengths = [
        max(0.0, min(
            1.0,
            (line_light_level - sensor.getValue()) /
            (line_light_level - line_dark_level)))
        for sensor in line_sensors
    ]
    left, center, right = strengths
    contrast = max(strengths) - min(strengths)
    if center >= line_min_strength and contrast < 0.12:
        return 0.0
    if max(strengths) >= line_min_strength and contrast >= 0.12:
        return (left - right) / sum(strengths)
    return None


def follow_platform_line():
    global line_last_error, line_integral_error, last_line_direction
    error = read_line_error()
    if error is None:
        drive(transfer_speed * 0.65, last_line_direction * 0.12)
        return
    dt = time_step / 1000.0
    line_integral_error = max(
        -0.5, min(0.5, line_integral_error + error * dt))
    derivative = (error - line_last_error) / dt
    angular_speed = max(-0.35, min(
        0.35,
        line_kp * error + line_ki * line_integral_error +
        line_kd * derivative))
    drive(transfer_speed, angular_speed)
    if abs(error) > 0.08:
        last_line_direction = 1.0 if error > 0.0 else -1.0
    line_last_error = error


def rotation_since_start():
    deltas = [
        encoder.getValue() - start
        for encoder, start in zip(encoders, turn_start_encoders)
    ]
    left_rotation = (deltas[0] + deltas[2]) / 2.0
    right_rotation = (deltas[1] + deltas[3]) / 2.0
    return (right_rotation - left_rotation) * wheel_radius / (
        2.0 * half_track)


def distance_since_start():
    deltas = [
        encoder.getValue() - start
        for encoder, start in zip(encoders, turn_start_encoders)
    ]
    return abs(sum(deltas) / len(deltas) * wheel_radius)


def begin_turn(next_state):
    global state, turn_start_encoders, line_last_error, line_integral_error
    turn_start_encoders = encoder_values()
    state = next_state
    line_last_error = 0.0
    line_integral_error = 0.0


def stop():
    for wheel in wheels:
        wheel.setVelocity(0.0)


link.send("READY:EAST")
print("Robot 2 relay controller connected", flush=True)
while robot.step(time_step) != -1:
    rclpy.spin_once(link, timeout_sec=0.0)
    while link.commands:
        command = link.commands.pop(0)
        if command.startswith("HANDOFF:") and side == "WEST" and state == "idle":
            active_color = command.split(":", 1)[1]
            link.send(f"READY:{active_color}:WEST")
            print("Cube received for west transfer:", active_color, flush=True)
        elif command.startswith("HANDOFF:") and side == "EAST" and state == "idle":
            active_color = command.split(":", 1)[1]
            begin_turn("backing_away_west")
            print("Backing away from east fence before turn with",
                  active_color, flush=True)
        elif command == "RETURN" and side == "WEST" and state == "idle":
            begin_turn("turning_east")
            print("Rotating back toward the east side", flush=True)

    if state == "backing_away_west":
        drive_x(-transfer_speed)
        if distance_since_start() >= fence_backoff_distance:
            stop()
            begin_turn("turning_west")
            print("Clear of east fence; rotating 180 degrees", flush=True)
    elif state == "turning_west":
        drive_rotation(turn_speed)
        if abs(rotation_since_start()) >= turn_angle:
            stop()
            state = "moving_west"
            print("Robot 2 facing west; crossing the platform", flush=True)
    elif state == "turning_east":
        drive_rotation(turn_speed)
        if abs(rotation_since_start()) >= turn_angle:
            stop()
            state = "moving_east"
            print("Robot 2 facing east; returning across the platform", flush=True)
    elif state == "moving_west":
        follow_platform_line()
        if fence_sensor.getValue() >= fence_detection_level:
            stop()
            side = "WEST"
            state = "idle"
            link.send(f"READY:{active_color}:WEST")
            print("Robot 2 reached west fence; ready for retrieval",
                  flush=True)
    elif state == "moving_east":
        follow_platform_line()
        if fence_sensor.getValue() >= fence_detection_level:
            stop()
            side = "EAST"
            state = "idle"
            link.send("READY:EAST")
            active_color = None
            print("Robot 2 reached east fence; ready for handoff",
                  flush=True)
    elif state == "idle":
        stop()
        status_timer += 1
        if status_timer >= max(1, int(1.0 / (time_step / 1000.0))):
            link.send(f"READY:{side}")
            status_timer = 0

link.destroy_node()
rclpy.shutdown()
