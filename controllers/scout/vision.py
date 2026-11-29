"""Survivor detection: finds red objects in the e-puck camera image.

Survivors are red cylinders (SPEC §1). A pixel counts as red when its red
channel is not too dark and at least RED_RATIO times its green and its blue.
A ratio, not a fixed difference, because the side of a cylinder in shadow is
much darker (about B, G, R = 14, 11, 71 in maze_a) than the lit side (about
24, 23, 186) but still clearly red. All red pixels in
the image are treated as one object; two survivors in view at the same time
are rare, and the next frame catches the second one once the first is behind.

Devices: the e-puck camera ("camera"). It is passed in through `init()`, so
this module never imports Webots and `find_red_blob` can be tested with pytest.
"""

import math
from typing import TYPE_CHECKING

import numpy as np

import config
from datatypes import Detection, Pose

if TYPE_CHECKING:
    from controller import Camera

# Camera device, set once by init().
_camera: "Camera | None" = None


def find_red_blob(image: bytes, width: int, height: int, fov_rad: float) -> Detection | None:
    """Look for a red object in a camera image.

    Args:
        image: Raw image as returned by Camera.getImage(): 4 bytes per pixel
            in the order blue, green, red, alpha, row by row.
        width: Image width in pixels.
        height: Image height in pixels.
        fov_rad: Horizontal field of view of the camera, in radians.

    Returns:
        A Detection, or None if fewer than SURVIVOR_MIN_AREA_PX red pixels.
    """
    pixels = np.frombuffer(image, dtype=np.uint8).reshape(height, width, 4)
    # Use signed integers so that "red minus green" cannot wrap around below 0.
    blue = pixels[:, :, 0].astype(np.int16)
    green = pixels[:, :, 1].astype(np.int16)
    red = pixels[:, :, 2].astype(np.int16)
    is_red = (
        (red >= config.RED_MIN_VALUE)
        & (red >= config.RED_RATIO * green)
        & (red >= config.RED_RATIO * blue)
    )

    area_px = int(is_red.sum())
    if area_px < config.SURVIVOR_MIN_AREA_PX:
        return None

    # Bearing from the horizontal position of the blob's centre (pinhole
    # camera model). focal_px is the distance from the lens to the image plane
    # measured in pixels. A blob left of centre gives a positive angle, which
    # matches the counter-clockwise heading convention.
    columns = np.nonzero(is_red)[1]
    centre_x = float(columns.mean()) + 0.5  # +0.5: centre of the pixel
    focal_px = (width / 2) / math.tan(fov_rad / 2)
    bearing_rad = math.atan((width / 2 - centre_x) / focal_px)

    # The image area of an object shrinks with the square of its distance,
    # so distance = sqrt(K / area), with K calibrated in config.
    distance_m = math.sqrt(config.SURVIVOR_AREA_COEFF_PX_M2 / area_px)
    return Detection(bearing_rad, distance_m, area_px)


def survivor_position(pose: Pose, detection: Detection) -> tuple[float, float]:
    """Estimate the world position of a detected survivor.

    Args:
        pose: Robot pose when the image was taken.
        detection: The detection from that image.

    Returns:
        The survivor's (x, y) position in metres.
    """
    angle = pose.heading + detection.bearing_rad
    return (
        pose.x + detection.distance_m * math.cos(angle),
        pose.y + detection.distance_m * math.sin(angle),
    )


def init(camera: "Camera", time_step_ms: int) -> None:
    """Set up the camera. Call once before detect_survivor().

    Args:
        camera: The robot's camera device.
        time_step_ms: Simulation time step in milliseconds; a new image is
            taken at this rate.
    """
    global _camera
    _camera = camera
    camera.enable(time_step_ms)


def detect_survivor() -> Detection | None:
    """Look for a survivor in the current camera image (SPEC §8)."""
    if _camera is None:
        raise RuntimeError("vision.init() must be called before detect_survivor()")
    image = _camera.getImage()
    if not image:
        return None  # no image yet in the first simulation step
    return find_red_blob(image, _camera.getWidth(), _camera.getHeight(), _camera.getFov())
