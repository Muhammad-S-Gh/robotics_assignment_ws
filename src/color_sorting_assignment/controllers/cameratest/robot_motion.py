class MecanumDrive:
    wheel_radius = 0.05
    lever_arm = 0.386
    max_wheel_speed = 14.0
    wheel_names = ("wheel1", "wheel2", "wheel3", "wheel4")

    def __init__(self, robot):
        self.wheels = [robot.getDevice(name) for name in self.wheel_names]
        for wheel in self.wheels:
            wheel.setPosition(float("inf"))
            wheel.setVelocity(0.0)

    def stop(self):
        self.drive(0.0, 0.0, 0.0)

    def turn_90(self, robot, direction, omega, duration):
        webots_step_ms = int(robot.getBasicTimeStep())
        end_time = robot.getTime() + duration

        while robot.getTime() < end_time:
            self.drive(0.0, 0.0, direction * omega)
            if robot.step(webots_step_ms) == -1:
                self.stop()
                return False

        self.stop()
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

        for wheel, speed in zip(self.wheels, speeds):
            wheel.setVelocity(speed)
