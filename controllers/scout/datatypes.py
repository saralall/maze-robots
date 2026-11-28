"""Small data types shared by the motion, sensing, vision and mapping modules.

They live in their own pure module so that `mapping.py` and the tests can use
them without importing Webots. The module is not called `types.py` because
Webots puts the controller folder on `sys.path`, where that name would hide
Python's built-in `types` module.

This module uses no devices.
"""

from dataclasses import dataclass


@dataclass(frozen=True)
class Pose:
    """Robot pose in the shared world frame.

    Attributes:
        x: Position along the world x axis (east), in metres.
        y: Position along the world y axis (north), in metres.
        heading: Direction the robot faces, in radians, counter-clockwise from
            the +x axis (0 = east, pi/2 = north).
    """

    x: float
    y: float
    heading: float


@dataclass(frozen=True)
class Openings:
    """Which sides of the robot have no wall, relative to its heading.

    Attributes:
        front: True if the way ahead is open.
        left: True if there is an opening on the left.
        right: True if there is an opening on the right.
    """

    front: bool
    left: bool
    right: bool


@dataclass(frozen=True)
class Detection:
    """A red object (possible survivor) seen by the camera.

    Attributes:
        bearing_rad: Angle from the camera axis to the object, in radians.
            Positive means the object is to the left (counter-clockwise),
            matching the heading convention of `Pose`.
        distance_m: Estimated distance to the object, in metres.
        area_px: Number of red pixels in the image.
    """

    bearing_rad: float
    distance_m: float
    area_px: int
