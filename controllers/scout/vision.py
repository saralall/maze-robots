import math
from dataclasses import dataclass

import numpy as np

import config


@dataclass
class Detection:
    """A red object in the image, bearing_rad is positive to the left, like the heading"""

    bearing_rad: float
    distance_m: float


def find_red_blob(image, width, height, fov_rad):
    """
    Find the red object (a survivor) in a raw BGRA camera image, None if there are no red pixels.

    A pixel is red if red is at least RED_MIN_VALUE and at least RED_RATIO times green and
    blue. A ratio works better than a fixed difference: the shadowed side of a survivor is
    much darker than the lit side, but still clearly red.

    All red pixels count as one object, two survivors are rarely in view at once. The
    bearing (the angle to the survivor) comes from the column of the blob's centre, with
    focal_px the distance from the lens to the image in pixels. A survivor looks smaller
    the farther away it is: its area shrinks with the square of the distance, so
    distance = sqrt(K / area).
    """
    pixels = np.frombuffer(image, dtype=np.uint8).reshape(height, width, 4)
    # signed integers, so that "red minus green" cannot wrap around below 0
    blue = pixels[:, :, 0].astype(np.int16)
    green = pixels[:, :, 1].astype(np.int16)
    red = pixels[:, :, 2].astype(np.int16)
    is_red = (red >= config.RED_MIN_VALUE) & (red >= config.RED_RATIO * green) & (red >= config.RED_RATIO * blue)

    area_px = int(is_red.sum())
    if area_px == 0:
        return None

    columns = np.nonzero(is_red)[1]
    # +0.5: the centre of the pixel
    centre_x = float(columns.mean()) + 0.5
    focal_px = (width / 2) / math.tan(fov_rad / 2)
    bearing_rad = math.atan((width / 2 - centre_x) / focal_px)

    distance_m = math.sqrt(config.SURVIVOR_AREA_COEFF_PX_M2 / area_px)
    return Detection(bearing_rad, distance_m)


def survivor_position(pose, detection):
    """World (x, y) in metres of a survivor seen from pose"""
    angle = pose.heading + detection.bearing_rad
    return (
        pose.x + detection.distance_m * math.cos(angle),
        pose.y + detection.distance_m * math.sin(angle),
    )


def detect_survivor(camera):
    """Look for a survivor in the camera's current image, None also in the first step, before the first image"""
    image = camera.getImage()
    if not image:
        return None
    return find_red_blob(image, camera.getWidth(), camera.getHeight(), camera.getFov())
