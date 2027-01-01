import numpy as np
import cv2

from controller import Robot
from pid import PID


# ==========================================
# 1. ROBOT INITIALIZATION
# ==========================================

robot = Robot()

timestep = int(robot.getBasicTimeStep())
dt = timestep / 1000.0

camera = robot.getDevice("front_camera")
camera.enable(timestep)


# ==========================================
# 2. PARAMETERS
# ==========================================

# Line detection
BLACK_THRESHOLD = 54

# PID
KP = 4
KI = 0.0
KD = 0.0

MAX_OMEGA = 10

# Normal movement
FORWARD_SPEED = 0.1

# Recovery
RECOVERY_SPEED = 0.1
RECOVERY_MIN_OMEGA = 0.6
MAX_LOST_TIME = 30

# 90-degree rotation
TURN_ANGLE = np.pi / 2
TURN_OMEGA = 1.5  # rad/s
TURN_DURATION = TURN_ANGLE / TURN_OMEGA
# ==========================================
# 3. PID INITIALIZATION
# ==========================================

pid = PID(KP, KI, KD)


# ==========================================
# 4. MECANUM WHEEL INITIALIZATION
# ==========================================

wheel_names = [
    "wheel1",
    "wheel2",
    "wheel3",
    "wheel4"
]

wheels = [robot.getDevice(name) for name in wheel_names]

for wheel in wheels:
    wheel.setPosition(float('inf'))
    wheel.setVelocity(0.0)


WHEEL_RADIUS = 0.05
K = 0.386
MAX_WHEEL_SPEED = 14.0


def drive(vx, vy, omega):

    # Calculate wheel speeds
    speeds = [
        (vx - vy - K * omega) / WHEEL_RADIUS,
        (vx + vy + K * omega) / WHEEL_RADIUS,
        (vx + vy - K * omega) / WHEEL_RADIUS,
        (vx - vy + K * omega) / WHEEL_RADIUS
    ]

    max_speed = max(abs(s) for s in speeds)

    if max_speed > MAX_WHEEL_SPEED:

        # Preserve rotation first
        rotation_speeds = [
            -K * omega / WHEEL_RADIUS,
             K * omega / WHEEL_RADIUS,
            -K * omega / WHEEL_RADIUS,
             K * omega / WHEEL_RADIUS
        ]

        translation_speeds = [
            (vx - vy) / WHEEL_RADIUS,
            (vx + vy) / WHEEL_RADIUS,
            (vx + vy) / WHEEL_RADIUS,
            (vx - vy) / WHEEL_RADIUS
        ]

        max_rotation = max(abs(s) for s in rotation_speeds)

        if max_rotation >= MAX_WHEEL_SPEED:
            scale = MAX_WHEEL_SPEED / max_rotation
            speeds = [s * scale for s in rotation_speeds]

        else:
            remaining = MAX_WHEEL_SPEED - max_rotation

            max_translation = max(abs(s) for s in translation_speeds)

            scale = min(1.0, remaining / max_translation) if max_translation > 0 else 0.0

            speeds = [
                r + t * scale
                for r, t in zip(rotation_speeds, translation_speeds)
            ]

    for wheel, speed in zip(wheels, speeds):
        wheel.setVelocity(speed)


def turn_90(direction=1):

    """
    direction =  1 : turn left (CCW)
    direction = -1 : turn right (CW)
    """

    elapsed = 0.0

    while elapsed < TURN_DURATION:

        if robot.step(timestep) == -1:
            return

        drive(0.0, 0.0, direction * TURN_OMEGA)

        elapsed += dt

    drive(0.0, 0.0, 0.0)

# ==========================================
# 5. LINE POSITION DETECTION
# ==========================================

def get_line_x(mask, y, band=3):

    centers = []

    for row in range(
        max(0, y - band),
        min(mask.shape[0], y + band + 1)
    ):

        xs = np.where(mask[row] > 0)[0]

        if len(xs) < 2:
            continue

        # Separate disconnected segments
        splits = np.where(np.diff(xs) > 1)[0] + 1
        segments = np.split(xs, splits)

        # Select the widest segment
        longest = max(segments, key=len)

        if len(longest) >= 2:
            center = (longest[0] + longest[-1]) / 2
            centers.append(center)

    if not centers:
        return None

    return int(np.median(centers))


# ==========================================
# 6. RECOVERY VARIABLES
# ==========================================

last_error = 0.0
last_omega = 0.0

# Last known turning direction:
# +1 = positive omega
# -1 = negative omega
#  0 = unknown
last_turn_direction = 0

lost_time = 0.0


# ==========================================
# 7. MAIN LOOP
# ==========================================

while robot.step(timestep) != -1:

    image = camera.getImage()

    if image is None:
        drive(0.0, 0.0, 0.0)
        continue

    width = camera.getWidth()
    height = camera.getHeight()

    # Convert Webots image to OpenCV
    frame = np.frombuffer(
        image,
        dtype=np.uint8
    ).reshape((height, width, 4))

    frame = cv2.cvtColor(
        frame,
        cv2.COLOR_BGRA2BGR
    )


    # ======================================
    # 8. BLACK LINE MASK
    # ======================================

    gray = cv2.cvtColor(
        frame,
        cv2.COLOR_BGR2GRAY
    )

    blurred = cv2.GaussianBlur(
        gray,
        (5, 5),
        0
    )

    _, mask = cv2.threshold(
        blurred,
        BLACK_THRESHOLD,
        255,
        cv2.THRESH_BINARY_INV
    )

    kernel = np.ones((3, 3), np.uint8)

    mask = cv2.erode(
        mask,
        kernel,
        iterations=1
    )

    mask = cv2.dilate(
        mask,
        kernel,
        iterations=2
    )


    # ======================================
    # 9. MULTI-POINT TRACKING
    # ======================================

    result = frame.copy()

    near_y = int(height * 0.85)
    middle_y = int(height * 0.60)
    far_y = int(height * 0.35)

    near_x = get_line_x(mask, near_y)
    middle_x = get_line_x(mask, middle_y)
    far_x = get_line_x(mask, far_y)

    # Draw scanlines
    for y in [near_y, middle_y, far_y]:

        cv2.line(
            result,
            (0, y),
            (width, y),
            (255, 0, 0),
            1
        )

    # Draw detected points
    points = [
        (near_x, near_y, (0, 0, 255)),
        (middle_x, middle_y, (0, 255, 0)),
        (far_x, far_y, (255, 0, 255))
    ]

    for x, y, color in points:

        if x is not None:

            cv2.circle(
                result,
                (x, y),
                5,
                color,
                -1
            )


    # ======================================
    # 10. CALCULATE TRACKING ERROR
    # ======================================

    # ======================================
# 10. CALCULATE ANTICIPATORY ERROR
# ======================================

    line_detected = False

    center = width / 2

    if near_x is not None or middle_x is not None:

        # Normalize each point relative to image center
        near_error = (
            (near_x - center) / center
            if near_x is not None else None
        )

        middle_error = (
            (middle_x - center) / center
            if middle_x is not None else None
        )

        far_error = (
            (far_x - center) / center
            if far_x is not None else None
        )

        # Give more importance to the far point
        if near_error is not None and middle_error is not None and far_error is not None:

            position_error = (
                0.15 * near_error +
                0.30 * middle_error +
                0.55 * far_error
            )

            # Detect curvature using all three points
            curvature_error = (
                far_x - 2 * middle_x + near_x
            ) / center

            # Amplify the curve response
            error = position_error + 0.5 * curvature_error

        elif near_error is not None and middle_error is not None:

            error = 0.4 * near_error + 0.6 * middle_error

        elif middle_error is not None and far_error is not None:

            error = 0.3 * middle_error + 0.7 * far_error

        else:

            error = near_error if near_error is not None else middle_error

        error = np.clip(error, -1.0, 1.0)

        line_detected = True


        # ==================================
        # 11. NORMAL PID CONTROL
        # ==================================

        omega = pid.update(error, dt)

        omega = np.clip(
            omega,
            -MAX_OMEGA,
            MAX_OMEGA
        )
        omega *= 3
        drive(
            FORWARD_SPEED,
            0.0,
            omega
        )

        # Save tracking information
        last_error = error
        last_omega = omega

        if abs(omega) > 0.08:
            last_turn_direction = (
                1 if omega > 0 else -1
            )

        lost_time = 0.0
        line_detected = True

        cv2.putText(
            result,
            f"TRACKING | Error: {error:.2f} | Omega: {omega:.2f}",
            (10, 25),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (0, 255, 0),
            1
        )


    # ======================================
    # 12. LINE-LOSS RECOVERY
    # ======================================

    if not line_detected:

        lost_time += dt

        if lost_time <= MAX_LOST_TIME:

            # Continue using the last steering command
            recovery_omega = last_omega

            # Ensure sufficient turning force
            if abs(recovery_omega) < RECOVERY_MIN_OMEGA:

                recovery_omega = (
                    last_turn_direction * RECOVERY_MIN_OMEGA
                )

            recovery_omega = np.clip(
                recovery_omega,
                -MAX_OMEGA,
                MAX_OMEGA
            )
            recovery_omega *= 3
            drive(
                RECOVERY_SPEED,
                0.0,
                recovery_omega
            )

            cv2.putText(
                result,
                f"RECOVERING | Time: {lost_time:.2f}s",
                (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 165, 255),
                2
            )

        else:

            # Stop after timeout
            drive(0.0, 0.0, 0.0)

            cv2.putText(
                result,
                "LINE LOST - STOPPED",
                (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 0, 255),
                2
            )


    # ======================================
    # 13. DISPLAY
    # ======================================

    cv2.imshow(
        "Line Tracking",
        result
    )

    cv2.waitKey(1)


# ==========================================
# 14. CLEANUP
# ==========================================

drive(0.0, 0.0, 0.0)

cv2.destroyAllWindows()