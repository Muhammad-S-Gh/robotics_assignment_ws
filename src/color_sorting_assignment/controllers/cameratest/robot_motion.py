def millis(robot):
    """Return Webots simulation time in milliseconds."""
    return int(robot.getTime() * 1000)


class MecanumDrive:
    wheel_radius = 0.05
    lever_arm = 0.386
    max_wheel_speed = 14.0
    wheel_names = ("wheel1", "wheel2", "wheel3", "wheel4")

    def __init__(self, robot):
        self.wheels = [robot.getDevice(name) for name in self.wheel_names]
        self.last_wheel_speeds = ()
        for wheel in self.wheels:
            wheel.setPosition(float("inf"))
            wheel.setVelocity(0.0)

    def stop(self):
        self.drive(0.0, 0.0, 0.0)

    def drive_straight_for(self, robot, speed, duration_ms):
        webots_step_ms = int(robot.getBasicTimeStep())
        start_time_ms = millis(robot)
        print(
            f"[PRE-TURN] driving straight at {speed} m/s "
            f"for {duration_ms} ms",
            flush=True,
        )

        step_count = 0
        while millis(robot) - start_time_ms < duration_ms:
            self.drive(speed, 0.0, 0.0)
            if step_count == 0:
                print(
                    f"[PRE-TURN] wheel velocity commands="
                    f"{tuple(round(value, 3) for value in self.last_wheel_speeds)}",
                    flush=True,
                )
            if robot.step(webots_step_ms) == -1:
                self.stop()
                print("[PRE-TURN] simulation stopped during straight drive.",
                      flush=True)
                return False
            step_count += 1

        self.stop()
        print(
            f"[PRE-TURN] complete elapsed={millis(robot) - start_time_ms} ms, "
            f"steps={step_count}; wheel commands stopped.",
            flush=True,
        )
        return True

    def turn_90(self, robot, direction, omega, duration_ms):
        webots_step_ms = int(robot.getBasicTimeStep())
        start_time_ms = millis(robot)
        print(
            f"[TURN] start direction={direction}, omega={omega} rad/s, "
            f"duration={duration_ms} ms, step={webots_step_ms} ms",
            flush=True,
        )
        if duration_ms < webots_step_ms:
            print(
                "[TURN][WARNING] duration is shorter than one simulation step.",
                flush=True,
            )

        step_count = 0
        while millis(robot) - start_time_ms < duration_ms:
            self.drive(0.0, 0.0, direction * omega)
            if step_count == 0:
                print(
                    f"[TURN] wheel velocity commands="
                    f"{tuple(round(speed, 3) for speed in self.last_wheel_speeds)}",
                    flush=True,
                )
            if robot.step(webots_step_ms) == -1:
                self.stop()
                print("[TURN] simulation stopped during turn.", flush=True)
                return False
            step_count += 1

        self.stop()
        print(
            f"[TURN] complete elapsed={millis(robot) - start_time_ms} ms, "
            f"steps={step_count}; wheel commands stopped.",
            flush=True,
        )
        return True

    def drive(self, vx, vy, omega):
        radius = self.wheel_radius
        lever = self.lever_arm
        speeds = [
            (vx - vy - lever * omega) / radius,
            (vx + vy + lever * omega) / radius,
            (vx + vy - lever * omega) / radius,
            (vx - vy + lever * omega) / radius,
        ]

        if max(abs(speed) for speed in speeds) > self.max_wheel_speed:
            rotation_speeds = [
                -lever * omega / radius,
                lever * omega / radius,
                -lever * omega / radius,
                lever * omega / radius,
            ]
            translation_speeds = [
                (vx - vy) / radius,
                (vx + vy) / radius,
                (vx + vy) / radius,
                (vx - vy) / radius,
            ]
            max_rotation = max(abs(speed) for speed in rotation_speeds)

            if max_rotation >= self.max_wheel_speed:
                scale = self.max_wheel_speed / max_rotation
                speeds = [speed * scale for speed in rotation_speeds]
            else:
                remaining = self.max_wheel_speed - max_rotation
                max_translation = max(
                    abs(speed) for speed in translation_speeds
                )
                scale = (
                    min(1.0, remaining / max_translation)
                    if max_translation > 0 else 0.0
                )
                speeds = [
                    rotation + translation * scale
                    for rotation, translation
                    in zip(rotation_speeds, translation_speeds)
                ]

        self.last_wheel_speeds = tuple(speeds)
        for wheel, speed in zip(self.wheels, speeds):
            wheel.setVelocity(speed)
