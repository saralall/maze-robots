"""Tests for vision.py: red blob detection on synthetic camera images."""

import math

import numpy as np
import pytest

import config
from datatypes import Detection, Pose
from vision import find_red_blob, survivor_position

WIDTH = 52
HEIGHT = 39
FOV_RAD = 0.84


def make_image(red_columns: range = range(0), red_rows: range = range(0)) -> bytes:
    """Return a grey BGRA image with an optional red rectangle.

    Args:
        red_columns: Pixel columns of the red rectangle.
        red_rows: Pixel rows of the red rectangle.
    """
    pixels = np.full((HEIGHT, WIDTH, 4), 128, dtype=np.uint8)  # mid grey
    for row in red_rows:
        for col in red_columns:
            pixels[row, col] = (20, 20, 220, 255)  # blue, green, red, alpha
    return pixels.tobytes()


def test_no_red_gives_none() -> None:
    """A grey image contains no survivor."""
    assert find_red_blob(make_image(), WIDTH, HEIGHT, FOV_RAD) is None


def test_tiny_blob_is_noise() -> None:
    """Fewer red pixels than the minimum area are ignored."""
    image = make_image(range(10, 12), range(10, 12))  # 4 pixels
    assert 4 < config.SURVIVOR_MIN_AREA_PX
    assert find_red_blob(image, WIDTH, HEIGHT, FOV_RAD) is None


def test_centred_blob_has_zero_bearing() -> None:
    """A blob in the middle of the image is straight ahead."""
    image = make_image(range(22, 30), range(15, 25))
    detection = find_red_blob(image, WIDTH, HEIGHT, FOV_RAD)
    assert detection is not None
    assert detection.area_px == 80
    assert detection.bearing_rad == pytest.approx(0.0, abs=1e-9)


def test_bearing_sign_left_positive_right_negative() -> None:
    """Objects on the left give a positive bearing, on the right a negative one."""
    left = find_red_blob(make_image(range(8), range(15, 25)), WIDTH, HEIGHT, FOV_RAD)
    right = find_red_blob(make_image(range(44, 52), range(15, 25)), WIDTH, HEIGHT, FOV_RAD)
    assert left is not None
    assert right is not None
    assert left.bearing_rad > 0
    assert right.bearing_rad < 0
    # The edge of the image is at most half the field of view away.
    assert left.bearing_rad < FOV_RAD / 2


def test_bigger_blob_is_closer() -> None:
    """With the area model, four times the area means half the distance."""
    small = find_red_blob(make_image(range(20, 30), range(15, 20)), WIDTH, HEIGHT, FOV_RAD)
    big = find_red_blob(make_image(range(20, 30), range(10, 30)), WIDTH, HEIGHT, FOV_RAD)
    assert small is not None
    assert big is not None
    assert big.distance_m == pytest.approx(small.distance_m / 2)


def test_dark_red_and_orange_are_not_red() -> None:
    """Dim red or red mixed with green (orange) does not count as a survivor."""
    pixels = np.full((HEIGHT, WIDTH, 4), 128, dtype=np.uint8)
    pixels[10:20, 0:20] = (10, 10, 40, 255)  # too dark
    pixels[10:20, 30:50] = (20, 180, 230, 255)  # orange: green too strong
    assert find_red_blob(pixels.tobytes(), WIDTH, HEIGHT, FOV_RAD) is None


def test_survivor_in_shadow_is_red() -> None:
    """The dark, shadowed side of a survivor (measured in maze_a) still counts as red."""
    pixels = np.full((HEIGHT, WIDTH, 4), 128, dtype=np.uint8)
    pixels[:, 20:52] = (14, 11, 71, 255)
    detection = find_red_blob(pixels.tobytes(), WIDTH, HEIGHT, FOV_RAD)
    assert detection is not None
    assert detection.area_px == HEIGHT * 32


def test_walls_and_floor_are_not_red() -> None:
    """A wall pixel and a reddish wooden floor pixel do not count as red."""
    pixels = np.full((HEIGHT, WIDTH, 4), 128, dtype=np.uint8)
    pixels[:, 0:26] = (60, 63, 74, 255)  # wall (B, G, R)
    pixels[:, 26:52] = (70, 100, 141, 255)  # wood: red - green = 41
    assert find_red_blob(pixels.tobytes(), WIDTH, HEIGHT, FOV_RAD) is None


def test_survivor_position_uses_heading_and_bearing() -> None:
    """The survivor lies at the measured distance along heading + bearing."""
    pose = Pose(1.0, 2.0, math.pi / 2)  # facing north
    straight = survivor_position(pose, Detection(0.0, 0.1, 50))
    assert straight == pytest.approx((1.0, 2.1))
    to_left = survivor_position(pose, Detection(math.pi / 2, 0.1, 50))
    assert to_left == pytest.approx((0.9, 2.0))
