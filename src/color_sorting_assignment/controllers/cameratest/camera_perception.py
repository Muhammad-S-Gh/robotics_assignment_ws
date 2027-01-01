import cv2
import numpy as np


def rgb_at(camera, x, y):
    image = camera.getImage()
    if image is None:
        return None

    width = camera.getWidth()
    return (
        camera.imageGetRed(image, width, x, y),
        camera.imageGetGreen(image, width, x, y),
        camera.imageGetBlue(image, width, x, y),
    )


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


def process_cube_camera(camera):
    image = camera.getImage()
    if image is None:
        return None, None

    width = camera.getWidth()
    height = camera.getHeight()
    frame = np.frombuffer(image, dtype=np.uint8).reshape((height, width, 4))
    frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    color_ranges = {
        "red": (((0, 80, 40), (12, 255, 255)),
                ((170, 80, 40), (179, 255, 255))),
        "yellow": (((15, 80, 40), (38, 255, 255)),),
        "green": (((38, 70, 40), (90, 255, 255)),),
        "blue": (((90, 70, 40), (140, 255, 255)),),
    }
    draw_colors = {
        "red": (0, 0, 255),
        "yellow": (0, 255, 255),
        "green": (0, 255, 0),
        "blue": (255, 0, 0),
    }

    kernel = np.ones((3, 3), dtype=np.uint8)
    frame_area = width * height
    detected_color = None
    largest_area = 0.0
    for color, ranges in color_ranges.items():
        mask = np.zeros((height, width), dtype=np.uint8)
        for lower, upper in ranges:
            mask = cv2.bitwise_or(
                mask,
                cv2.inRange(hsv, lower, upper),
            )
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE,
        )

        for contour in contours:
            area = cv2.contourArea(contour)
            if area < 60 or area > frame_area * 0.35:
                continue

            x, y, box_width, box_height = cv2.boundingRect(contour)
            if (
                x <= 1 or y <= 1 or
                x + box_width >= width - 1 or
                y + box_height >= height - 1
            ):
                continue
            aspect_ratio = box_width / box_height
            if not 0.45 <= aspect_ratio <= 2.2:
                continue

            draw_color = draw_colors[color]
            cv2.drawContours(frame, [contour], -1, draw_color, 2)
            cv2.rectangle(
                frame,
                (x, y),
                (x + box_width, y + box_height),
                draw_color,
                1,
            )
            cv2.putText(
                frame,
                color,
                (x, max(15, y - 5)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                draw_color,
                2,
            )
            if area > largest_area:
                largest_area = area
                detected_color = color

    if detected_color is None:
        cv2.putText(
            frame,
            "Cube: not detected",
            (10, 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (255, 255, 255),
            1,
        )

    return frame, detected_color


def camera_brightness(marker_sensor):
    image = marker_sensor.getImage()
    if image is None:
        return None

    width = marker_sensor.getWidth()
    height = marker_sensor.getHeight()
    x = width // 2
    y = height // 2
    return (
        marker_sensor.imageGetRed(image, width, x, y) +
        marker_sensor.imageGetGreen(image, width, x, y) +
        marker_sensor.imageGetBlue(image, width, x, y)
    ) / 3.0


def marker_turn_direction(left_brightness, right_brightness,
                          black_threshold, side_margin):
    left_black = (
        left_brightness is not None and
        left_brightness <= black_threshold
    )
    right_black = (
        right_brightness is not None and
        right_brightness <= black_threshold
    )

    if left_black and not right_black:
        return 1
    if right_black and not left_black:
        return -1
    if left_black and right_black:
        difference = left_brightness - right_brightness
        if abs(difference) < side_margin:
            return 1
        return 1 if difference < 0 else -1
    return 0


def get_line_x(mask, y, band=3):
    centers = []
    for row in range(max(0, y - band), min(mask.shape[0], y + band + 1)):
        xs = np.where(mask[row] > 0)[0]
        if len(xs) < 2:
            continue

        splits = np.where(np.diff(xs) > 1)[0] + 1
        segments = np.split(xs, splits)
        longest = max(segments, key=len)
        if len(longest) >= 2:
            centers.append((longest[0] + longest[-1]) / 2)

    if not centers:
        return None
    return int(np.median(centers))


def line_tracking_error(near_x, middle_x, far_x, width):
    if near_x is None and middle_x is None:
        return None

    center = width / 2
    near_error = (near_x - center) / center if near_x is not None else None
    middle_error = (
        (middle_x - center) / center if middle_x is not None else None
    )
    far_error = (far_x - center) / center if far_x is not None else None

    if near_error is not None and middle_error is not None and far_error is not None:
        position_error = (
            0.15 * near_error +
            0.30 * middle_error +
            0.55 * far_error
        )
        curvature_error = (far_x - 2 * middle_x + near_x) / center
        error = position_error + 0.5 * curvature_error
    elif near_error is not None and middle_error is not None:
        error = 0.4 * near_error + 0.6 * middle_error
    elif middle_error is not None and far_error is not None:
        error = 0.3 * middle_error + 0.7 * far_error
    else:
        error = near_error if near_error is not None else middle_error

    return float(np.clip(error, -1.0, 1.0))


def process_line_image(camera, image, black_threshold):
    width = camera.getWidth()
    height = camera.getHeight()
    frame = np.frombuffer(image, dtype=np.uint8).reshape((height, width, 4))
    frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    blurred = cv2.GaussianBlur(gray, (5, 5), 0)
    _, mask = cv2.threshold(
        blurred,
        black_threshold,
        255,
        cv2.THRESH_BINARY_INV
    )
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.erode(mask, kernel, iterations=1)
    mask = cv2.dilate(mask, kernel, iterations=2)

    near_y = int(height * 0.85)
    middle_y = int(height * 0.60)
    far_y = int(height * 0.35)
    near_x = get_line_x(mask, near_y)
    middle_x = get_line_x(mask, middle_y)
    far_x = get_line_x(mask, far_y)

    result = frame.copy()
    for y in (near_y, middle_y, far_y):
        cv2.line(result, (0, y), (width, y), (255, 0, 0), 1)

    points = (
        (near_x, near_y, (0, 0, 255)),
        (middle_x, middle_y, (0, 255, 0)),
        (far_x, far_y, (255, 0, 255)),
    )
    for x, y, color in points:
        if x is not None:
            cv2.circle(result, (x, y), 5, color, -1)

    error = line_tracking_error(near_x, middle_x, far_x, width)
    return result, error
