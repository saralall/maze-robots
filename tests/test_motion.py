"""Tests for controllers/scout/motion.py and the two controller configs.

Pure Python (no Webots). A tiny simulator feeds the follower synthetic sensor values
and checks its decisions: the sign of the steering, the three events (opening on the
right, wall ahead, hazard) and the turn sequences. The real behaviour in the dev
worlds is judged by scripts/run_motion_tests.py.
"""

import importlib.util
import math
import sys
import types
from pathlib import Path
from typing import Any

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "controllers" / "scout"))

import motion as wallfollow  # pyright: ignore[reportMissingImports]  # found via the sys.path line above
from motion import Sensors, State, WallFollower  # pyright: ignore[reportMissingImports]

NOTHING = 67.0  # IR reading with nothing in range
FLOOR, HAZARD = 770.0, 390.0  # floor sensor readings
ACCELERATION_DIP = 540.0  # lowest floor reading seen on plain floor, at 0.12 m/s (the robot pitches forward)


def load_config(width: str) -> Any:
    """Load controllers/motion_test_<width>/config.py as a fresh module (both are called config)."""
    path = ROOT / "controllers" / f"motion_test_{width}" / "config.py"
    spec = importlib.util.spec_from_file_location(f"config_{width}_{id(object())}", path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Rig:
    """Drives a WallFollower with synthetic sensors, one 32 ms step at a time."""

    def __init__(self, width: str = "30", mode: str = "p") -> None:
        """Create a follower for one of the two configs.

        Args:
            width: "30" or "12", the controller whose config is used.
            mode: "p" or "bang_bang".
        """
        self.cfg = load_config(width)
        self.cfg.MODE = mode
        self.follower = WallFollower(self.cfg)
        self.t = 0.0
        self.heading = 0.0
        self.travelled = 0.0
        self.last = (0.0, 0.0)

    def step(self, right: float = NOTHING, left: float = NOTHING, front: float = NOTHING,
             floor: float = FLOOR, heading: float | None = None, advance: float = 0.0) -> tuple[float, float]:
        """Run one step.

        Args:
            right: ps2 reading.
            left: ps5 reading.
            front: ps0 and ps7 reading.
            floor: reading of all three floor sensors.
            heading: Compass heading in radians (default: unchanged).
            advance: Distance driven in this step in metres.

        Returns:
            (left, right) wheel speeds in rad/s.
        """
        self.t += 0.032
        self.heading = self.heading if heading is None else heading
        self.travelled += advance
        ps = (front, NOTHING, right, NOTHING, NOTHING, left, NOTHING, front)
        self.last = self.follower.update(Sensors(self.t, ps, (floor,) * 3, self.heading, self.travelled))
        return self.last

    def run(self, steps: int, **readings: float) -> None:
        """Run several identical steps."""
        for _ in range(steps):
            self.step(**readings)


def turns_right(wheels: tuple[float, float]) -> bool:
    """True if the left wheel runs faster than the right one (the robot curves right)."""
    return wheels[0] > wheels[1]


# --- lane keeping --------------------------------------------------------------


def test_p_too_close_to_the_right_wall_steers_left() -> None:
    """A right IR reading above the target means the wall is too near: the robot curves left."""
    rig = Rig("30", "p")
    rig.run(3, right=rig.cfg.RIGHT_TARGET_IR + 60)
    assert not turns_right(rig.last)


def test_p_too_far_from_the_right_wall_steers_right() -> None:
    """A reading just inside the 'seen' range, below the target, curves the robot right."""
    rig = Rig("30", "p")
    rig.run(3, right=rig.cfg.WALL_SEEN_IR + 5)
    assert turns_right(rig.last)


def test_p_on_target_drives_straight() -> None:
    """Exactly on the target and aligned: both wheels run at the cruise speed."""
    rig = Rig("30", "p")
    rig.run(3, right=rig.cfg.RIGHT_TARGET_IR)
    expected = rig.cfg.CRUISE_SPEED_M_S / wallfollow.WHEEL_RADIUS_M
    assert rig.last == pytest.approx((expected, expected))


def test_bang_bang_steers_a_fixed_amount_outside_the_dead_band() -> None:
    """Inside the dead band: straight. Outside: the same fixed steering, left or right."""
    rig = Rig("30", "bang_bang")
    rig.run(3, right=rig.cfg.RIGHT_TARGET_IR + rig.cfg.BANG_BANG_DEADBAND_IR - 2)
    assert rig.last[0] == pytest.approx(rig.last[1])
    rig.run(3, right=rig.cfg.RIGHT_TARGET_IR + 80)
    steer_left = (rig.last[1] - rig.last[0]) * wallfollow.WHEEL_RADIUS_M / 2
    assert steer_left == pytest.approx(rig.cfg.BANG_BANG_STEER_M_S)
    rig.run(3, right=rig.cfg.WALL_SEEN_IR + 2)
    steer_right = (rig.last[0] - rig.last[1]) * wallfollow.WHEEL_RADIUS_M / 2
    assert steer_right == pytest.approx(rig.cfg.BANG_BANG_STEER_M_S)


def test_without_a_wall_the_robot_aims_a_little_to_the_right() -> None:
    """Nothing in reach (the start): it curves right until its heading is FIND_WALL_ANGLE_RAD right of the corridor."""
    rig = Rig("30", "p")
    rig.run(3)
    assert turns_right(rig.last)
    rig.run(3, heading=-rig.cfg.FIND_WALL_ANGLE_RAD)  # now it points where it should
    assert rig.last[0] == pytest.approx(rig.last[1])


def test_centring_uses_the_difference_of_both_sides() -> None:
    """In the 12.5 cm controller: too far left (left reading higher) curves right, and the other way round."""
    rig = Rig("12", "p")
    rig.run(3, right=100, left=140)
    assert turns_right(rig.last)
    rig.run(3, right=140, left=100)
    assert not turns_right(rig.last)
    rig.run(3, right=104, left=104)
    assert rig.last[0] == pytest.approx(rig.last[1])


def test_centring_ignores_a_missing_left_wall() -> None:
    """With an opening on the left the robot does not steer into it: it keeps its distance from the right wall."""
    rig = Rig("12", "p")
    rig.run(3, right=rig.cfg.RIGHT_TARGET_IR, left=NOTHING)
    assert rig.last[0] == pytest.approx(rig.last[1])


def test_wheel_speeds_never_exceed_the_motor_limit() -> None:
    """Even with a huge request the wheel speeds stay within the e-puck's 6.28 rad/s."""
    rig = Rig("30", "p")
    rig.cfg.CRUISE_SPEED_M_S = 0.5
    rig.run(3, right=rig.cfg.RIGHT_TARGET_IR)
    assert max(abs(w) for w in rig.last) <= wallfollow.MAX_WHEEL_SPEED_RAD_S


# --- events --------------------------------------------------------------------


def finish_turn(rig: Rig, target: float) -> None:
    """Pretend the robot has turned to a heading and let the turn state notice."""
    rig.heading = target
    for _ in range(rig.cfg.TURN_CONFIRM_STEPS + 1):
        rig.step(heading=target)


def test_opening_on_the_right_turns_right_after_the_pass_distance() -> None:
    """The right reading falls in a step: drive on PASS_DISTANCE_M, then turn right by 90 degrees."""
    rig = Rig("30", "p")
    rig.run(6, right=rig.cfg.RIGHT_TARGET_IR, advance=0.004)
    rig.run(4, right=NOTHING, advance=0.004)
    assert rig.follower.state == State.PASS_OPENING
    rig.step(right=NOTHING, advance=0.004)  # the step that enters a state stops the wheels; the next one drives
    assert rig.last[0] > 0 and rig.last[1] > 0
    rig.step(right=NOTHING, advance=rig.cfg.PASS_DISTANCE_M + 0.001)
    assert rig.follower.state == State.TURN
    finish_turn(rig, -math.pi / 2)
    assert rig.follower.state == State.FOLLOW
    assert rig.follower.nominal_rad == pytest.approx(-math.pi / 2)


def test_a_wall_that_slowly_drifts_out_of_reach_is_not_an_opening() -> None:
    """A reading that falls by about 1 count per step (1 cm/s away from the wall) must not start the right turn.

    An opening drops the reading from about the target to "nothing" within one step.
    """
    rig = Rig("30", "p")
    rig.run(6, right=rig.cfg.RIGHT_TARGET_IR, advance=0.004)
    for reading in range(int(rig.cfg.RIGHT_TARGET_IR), 66, -1):
        rig.step(right=reading, advance=0.004)
    rig.run(10, right=NOTHING, advance=0.004)
    assert rig.follower.state == State.FOLLOW


def test_no_new_opening_right_after_a_manoeuvre() -> None:
    """After a turn the history is empty and SETTLE_DISTANCE_M must be driven before an opening counts."""
    rig = Rig("30", "p")
    rig.run(2, front=150)  # wall ahead: turn left
    finish_turn(rig, math.pi / 2)
    rig.run(8, right=NOTHING)  # no distance driven yet
    assert rig.follower.state == State.FOLLOW


def test_wall_ahead_turns_left_and_a_dead_end_is_two_left_turns() -> None:
    """Front blocked: turn left 90 degrees. Blocked again (a dead end): another 90 degrees, so a U-turn."""
    rig = Rig("30", "p")
    rig.run(2, right=rig.cfg.RIGHT_TARGET_IR, front=150)
    assert rig.follower.state == State.TURN
    finish_turn(rig, math.pi / 2)
    assert rig.follower.nominal_rad == pytest.approx(math.pi / 2)
    rig.run(2, right=rig.cfg.RIGHT_TARGET_IR, front=150)
    finish_turn(rig, math.pi)
    assert abs(rig.follower.nominal_rad) == pytest.approx(math.pi)


def test_dead_end_counts_one_turnaround() -> None:
    """Two front-blocked left turns with a short drive between them count as one dead-end turnaround."""
    rig = Rig("30", "p")
    rig.run(2, right=rig.cfg.RIGHT_TARGET_IR, front=150)
    finish_turn(rig, math.pi / 2)
    assert rig.follower.turnarounds == 0
    rig.run(5, right=rig.cfg.RIGHT_TARGET_IR, advance=0.036)  # 18 cm across the dead end
    rig.run(2, right=rig.cfg.RIGHT_TARGET_IR, front=150)
    finish_turn(rig, math.pi)
    assert rig.follower.turnarounds == 1


def test_two_left_corners_far_apart_are_not_a_turnaround() -> None:
    """Left turns at two corners a wall length apart are normal corners, not a dead end."""
    rig = Rig("30", "p")
    rig.run(2, right=rig.cfg.RIGHT_TARGET_IR, front=150)
    finish_turn(rig, math.pi / 2)
    rig.run(20, right=rig.cfg.RIGHT_TARGET_IR, advance=0.03)  # 60 cm
    rig.run(2, right=rig.cfg.RIGHT_TARGET_IR, front=150)
    finish_turn(rig, math.pi)
    assert rig.follower.turnarounds == 0


def test_front_blocked_at_an_angle_only_realigns() -> None:
    """A side wall seen by the front sensors while the heading is far off the corridor direction: no left turn."""
    rig = Rig("30", "p")
    rig.run(3, right=rig.cfg.RIGHT_TARGET_IR)
    rig.run(2, right=rig.cfg.RIGHT_TARGET_IR, front=150, heading=-0.9)
    assert rig.follower.state == State.TURN
    finish_turn(rig, 0.0)
    assert rig.follower.nominal_rad == pytest.approx(0.0)


def test_hazard_is_a_u_turn_over_to_the_far_wall() -> None:
    """Hazard: back off, turn left, cross to the far wall, turn left again (heading reversed, on the other wall)."""
    rig = Rig("30", "p")
    rig.run(3, right=rig.cfg.RIGHT_TARGET_IR)
    rig.run(rig.cfg.HAZARD_CONFIRM_STEPS, right=rig.cfg.RIGHT_TARGET_IR, floor=HAZARD)
    assert rig.follower.state == State.BACK_OFF
    rig.step(advance=-rig.cfg.BACKOFF_DISTANCE_M - 0.001)
    assert rig.follower.state == State.TURN
    finish_turn(rig, math.pi / 2)
    assert rig.follower.state == State.CROSS
    rig.run(5, advance=0.002)  # still crossing, even though the right wall is not there
    assert rig.follower.state == State.CROSS
    rig.step(front=150)
    assert rig.follower.state == State.TURN
    finish_turn(rig, math.pi)
    assert rig.follower.state == State.FOLLOW
    assert abs(rig.follower.nominal_rad) == pytest.approx(math.pi)


def test_single_dark_floor_readings_are_not_a_hazard() -> None:
    """Fewer low floor readings in a row than HAZARD_CONFIRM_STEPS (a dip while accelerating) are ignored."""
    rig = Rig("30", "p")
    rig.run(3, right=rig.cfg.RIGHT_TARGET_IR)
    for _ in range(5):
        rig.run(rig.cfg.HAZARD_CONFIRM_STEPS - 1, right=rig.cfg.RIGHT_TARGET_IR, floor=HAZARD)
        rig.step(right=rig.cfg.RIGHT_TARGET_IR)
    assert rig.follower.state == State.FOLLOW


def test_bool_override_reads_text() -> None:
    """A bool setting overridden with "False" or "0" becomes False (bool("False") would be True)."""
    cfg = types.ModuleType("cfg")
    cfg.RADIO_ENABLED = True  # pyright: ignore[reportAttributeAccessIssue]
    for text, expected in (("False", False), ("0", False), ("true", True), ("1", True)):
        wallfollow.apply_overrides(cfg, [f"RADIO_ENABLED={text}"])
        assert cfg.RADIO_ENABLED is expected  # pyright: ignore[reportAttributeAccessIssue]


def test_hazard_count_restarts_at_a_turn() -> None:
    """Low readings before a turn and after it are not "in a row", so they don't add up to a hazard."""
    rig = Rig("30", "p")
    rig.run(3, right=rig.cfg.RIGHT_TARGET_IR)
    rig.run(rig.cfg.HAZARD_CONFIRM_STEPS - 2, right=rig.cfg.RIGHT_TARGET_IR, floor=HAZARD)
    rig.step(right=rig.cfg.RIGHT_TARGET_IR, front=150, floor=HAZARD)  # one short of a hazard, then a wall
    assert rig.follower.state == State.TURN
    rig.heading = math.pi / 2  # the turn is done; the floor stays dark the whole time
    for _ in range(rig.cfg.TURN_CONFIRM_STEPS):
        rig.step(right=rig.cfg.RIGHT_TARGET_IR, floor=HAZARD)
    assert rig.follower.state == State.FOLLOW
    rig.step(right=rig.cfg.RIGHT_TARGET_IR, floor=HAZARD)  # only the first low reading after the turn
    assert rig.follower.state == State.FOLLOW


def test_odometry_straight_line_along_heading() -> None:
    """Both wheels turning by the same angle move the estimate along the compass heading."""
    odo = wallfollow.Odometry(wallfollow.Pose(0.9, -0.3, 0.0))
    odo.update(5.0, 5.0, math.pi / 2)  # first reading only sets the reference
    angle = 0.1 / wallfollow.WHEEL_RADIUS_M  # 10 cm of wheel travel
    pose = odo.update(5.0 + angle, 5.0 + angle, math.pi / 2)
    assert pose.x == pytest.approx(0.9)
    assert pose.y == pytest.approx(-0.2)
    assert pose.heading == pytest.approx(math.pi / 2)
    assert odo.distance_m == pytest.approx(0.1)


def test_odometry_turn_in_place_does_not_move() -> None:
    """Wheels turning in opposite directions change the heading but not x and y."""
    odo = wallfollow.Odometry(wallfollow.Pose(0.0, 0.0, 0.0))
    odo.update(0.0, 0.0, 0.0)
    pose = odo.update(-1.0, 1.0, 0.5)
    assert (pose.x, pose.y) == pytest.approx((0.0, 0.0))
    assert pose.heading == pytest.approx(0.5)


def test_turning_is_a_left_turn_for_a_positive_error_and_always_ends() -> None:
    """A turn to a heading left of the robot spins it left; a turn that never arrives is stopped by the timeout."""
    rig = Rig("30", "p")
    rig.run(2, front=150)
    assert rig.last[0] < 0 < rig.last[1]  # left wheel back, right wheel forward
    for _ in range(int(rig.cfg.TURN_TIMEOUT_S / 0.032) + 5):
        rig.step(heading=0.0)  # the compass never changes
    assert rig.follower.state == State.FOLLOW
    assert any("timed out" in e for e in rig.follower.events)


# --- helpers and configs ----------------------------------------------------------


def test_heading_from_compass_matches_the_values_measured_in_webots() -> None:
    """The compass vector is (0, 1) facing east, (1, 0) facing north, (0, -1) west (checked in Webots R2025a)."""
    assert wallfollow.heading_from_compass((0.0, 1.0, 0.0)) == pytest.approx(0.0)
    assert wallfollow.heading_from_compass((1.0, 0.0, 0.0)) == pytest.approx(math.pi / 2)
    assert wallfollow.heading_from_compass((-1.0, 0.0, 0.0)) == pytest.approx(-math.pi / 2)
    assert abs(wallfollow.heading_from_compass((0.0, -1.0, 0.0))) == pytest.approx(math.pi)


def test_overrides_replace_config_values_and_reject_typos() -> None:
    """NAME=VALUE arguments change a setting with the type it has; an unknown name is an error."""
    cfg = load_config("30")
    applied = wallfollow.apply_overrides(cfg, ["1", "MODE=bang_bang", "CRUISE_SPEED_M_S=0.09"])
    assert applied == ["MODE=bang_bang", "CRUISE_SPEED_M_S=0.09"]
    assert cfg.MODE == "bang_bang" and cfg.CRUISE_SPEED_M_S == pytest.approx(0.09)
    with pytest.raises(AttributeError):
        wallfollow.apply_overrides(cfg, ["CRUISE_SPEED=0.09"])


def test_both_configs_define_the_same_settings() -> None:
    """The shared logic reads the same names from either config, so neither may miss one."""
    names = {w: {n for n in vars(load_config(w)) if n.isupper()} for w in ("30", "12")}
    assert names["30"] == names["12"]


@pytest.mark.parametrize("width", ["30", "12"])
def test_config_thresholds_separate_the_measured_readings(width: str) -> None:
    """Each threshold lies between the readings it must tell apart (values measured in Webots, see the PR)."""
    cfg = load_config(width)
    assert 67 < cfg.FRONT_BLOCKED_IR < 116  # nothing ... a wall 2 cm ahead
    assert HAZARD < cfg.HAZARD_GS_BELOW < FLOOR  # hazard (about 390) ... floor (about 770)
    assert cfg.HAZARD_GS_BELOW < ACCELERATION_DIP  # ... and below the dip when the robot accelerates hard
    assert cfg.RIGHT_LOST_IR < cfg.RIGHT_WAS_SEEN_IR  # an opening needs a drop
    assert 67 < cfg.RIGHT_LOST_IR and cfg.WALL_SEEN_IR > cfg.RIGHT_LOST_IR
    assert cfg.MODE in ("bang_bang", "p") and cfg.LATERAL_SOURCE in ("right_wall", "centre")
    assert cfg.CRUISE_SPEED_M_S / wallfollow.WHEEL_RADIUS_M < wallfollow.MAX_WHEEL_SPEED_RAD_S


def test_unknown_override_names_the_config_file() -> None:
    """A typo in an override fails, and the error names the module's own file."""
    cfg = types.ModuleType("supervisor_config")
    with pytest.raises(AttributeError, match=r"supervisor_config\.py has no setting 'VISUAL'"):
        wallfollow.apply_overrides(cfg, ["VISUAL=0"])
