"""Survivor detection: finds red objects in the e-puck camera image ("camera" device).

Survivors are red cylinders. All red pixels in the image are treated as one object; two
survivors in view at once are rare, and the next frame catches the second one.
"""

import math
from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np

import config
from motion import Pose

if TYPE_CHECKING:
    from controller import Camera


@dataclass(frozen=True)
class Detection:
    """A red object in the image. bearing_rad is positive to the left, like the heading."""

    bearing_rad: float
    distance_m: float
    area_px: int


def find_red_blob(image: bytes, width: int, height: int, fov_rad: float) -> Detection | None:
    """Find the red object in a raw BGRA camera image; None if fewer than SURVIVOR_MIN_AREA_PX red pixels."""
    pixels = np.frombuffer(image, dtype=np.uint8).reshape(height, width, 4)
    # Signed integers, so that "red minus green" cannot wrap around below 0.
    blue = pixels[:, :, 0].astype(np.int16)
    green = pixels[:, :, 1].astype(np.int16)
    red = pixels[:, :, 2].astype(np.int16)
    # A ratio, not a fixed difference: the shadowed side of a survivor (about B, G, R =
    # 14, 11, 71) is much darker than the lit side (24, 23, 186) but still clearly red.
    is_red = (red >= config.RED_MIN_VALUE) & (red >= config.RED_RATIO * green) & (red >= config.RED_RATIO * blue)

    area_px = int(is_red.sum())
    if area_px < config.SURVIVOR_MIN_AREA_PX:
        return None

    # Bearing from the blob centre's column (pinhole camera model); focal_px is the
    # lens-to-image distance in pixels.
    columns = np.nonzero(is_red)[1]
    centre_x = float(columns.mean()) + 0.5  # +0.5: centre of the pixel
    focal_px = (width / 2) / math.tan(fov_rad / 2)
    bearing_rad = math.atan((width / 2 - centre_x) / focal_px)

    # The image area shrinks with the square of the distance: distance = sqrt(K / area).
    distance_m = math.sqrt(config.SURVIVOR_AREA_COEFF_PX_M2 / area_px)
    return Detection(bearing_rad, distance_m, area_px)


def survivor_position(pose: Pose, detection: Detection) -> tuple[float, float]:
    """World (x, y) in metres of a survivor seen from pose."""
    angle = pose.heading + detection.bearing_rad
    return (
        pose.x + detection.distance_m * math.cos(angle),
        pose.y + detection.distance_m * math.sin(angle),
    )


def detect_survivor(camera: "Camera") -> Detection | None:
    """Look for a survivor in the camera's current image (the camera must be enabled)."""
    image = camera.getImage()
    if not image:
        return None  # no image yet in the first step
    return find_red_blob(image, camera.getWidth(), camera.getHeight(), camera.getFov())
