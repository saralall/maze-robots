import math

import pytest

import config
import motion as wallfollow
from motion import FollowerState, Sensors, WallFollower

# IR reading with nothing in range
NOTHING = 67.0
# floor sensor readings
FLOOR, HAZARD = 770.0, 390.0
# lowest floor reading seen on plain floor, at 0.12 m/s (the robot pitches forward)
ACCELERATION_DIP = 540.0


@pytest.fixture(autouse=True)
def restore_config(monkeypatch):
    """Tests change config values, monkeypatch puts every value back after each test"""
    for name in [name for name in vars(config) if name.isupper()]:
        monkeypatch.setattr(config, name, getattr(config, name))


class Rig:
    """Drives a WallFollower with synthetic sensors, one 32 ms step at a time"""

    def __init__(self, mode="p"):
        config.MODE = mode
        self.follower = WallFollower()
        self.t = 0.0
        self.heading = 0.0
        self.travelled = 0.0
        self.last = (0.0, 0.0)

    def step(
        self,
        right=NOTHING,
        left=NOTHING,
        front=NOTHING,
        floor=FLOOR,
        heading=None,
        advance=0.0,
    ):
        """
        Run one step.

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
        if heading is not None:
            self.heading = heading
        self.travelled += advance
        ps = (front, NOTHING, right, NOTHING, NOTHING, left, NOTHING, front)
        self.last = self.follower.update(Sensors(self.t, ps, (floor,) * 3, self.heading, self.travelled))
        return self.last

    def run(self, steps, right=NOTHING, left=NOTHING, front=NOTHING, floor=FLOOR, heading=None, advance=0.0):
        """Run several identical steps"""
        for _ in range(steps):
            self.step(right, left, front, floor, heading, advance)


def turns_right(wheels):
    """True if the left wheel runs faster than the right one (the robot curves right)"""
    return wheels[0] > wheels[1]


def test_p_too_close_to_the_right_wall_steers_left():
    """A right IR reading above the target means the wall is too near: the robot curves left"""
    rig = Rig("p")
    rig.run(3, right=config.RIGHT_TARGET_IR + 60)
    assert not turns_right(rig.last)


def test_p_too_far_from_the_right_wall_steers_right():
    """A reading just inside the 'seen' range, below the target, curves the robot right"""
    rig = Rig("p")
    rig.run(3, right=config.WALL_SEEN_IR + 5)
    assert turns_right(rig.last)


def test_p_on_target_drives_straight():
    """Exactly on the target and aligned: both wheels run at the cruise speed"""
    rig = Rig("p")
    rig.run(3, right=config.RIGHT_TARGET_IR)
    expected = config.CRUISE_SPEED_M_S / wallfollow.WHEEL_RADIUS_M
    assert rig.last == pytest.approx((expected, expected))


def test_bang_bang_steers_a_fixed_amount_outside_the_dead_band():
    """Inside the dead band: straight. Outside: the same fixed steering, left or right"""
    rig = Rig("bang_bang")
    rig.run(3, right=config.RIGHT_TARGET_IR + config.BANG_BANG_DEADBAND_IR - 2)
    assert rig.last[0] == pytest.approx(rig.last[1])
    rig.run(3, right=config.RIGHT_TARGET_IR + 80)
    steer_left = (rig.last[1] - rig.last[0]) * wallfollow.WHEEL_RADIUS_M / 2
    assert steer_left == pytest.approx(config.BANG_BANG_STEER_M_S)
    rig.run(3, right=config.WALL_SEEN_IR + 2)
    steer_right = (rig.last[0] - rig.last[1]) * wallfollow.WHEEL_RADIUS_M / 2
    assert steer_right == pytest.approx(config.BANG_BANG_STEER_M_S)


def test_without_a_wall_the_robot_aims_a_little_to_the_right():
    """Nothing in reach (the start): it curves right until its heading is FIND_WALL_ANGLE_RAD right of the corridor"""
    rig = Rig("p")
    rig.run(3)
    assert turns_right(rig.last)
    # now it points where it should
    rig.run(3, heading=-config.FIND_WALL_ANGLE_RAD)
    assert rig.last[0] == pytest.approx(rig.last[1])


def test_wheel_speeds_never_exceed_the_motor_limit():
    """Even with a huge request the wheel speeds stay within the e-puck's 6.28 rad/s"""
    rig = Rig("p")
    config.CRUISE_SPEED_M_S = 0.5
    rig.run(3, right=config.RIGHT_TARGET_IR)
    assert max(abs(w) for w in rig.last) <= wallfollow.MAX_WHEEL_SPEED_RAD_S


def finish_turn(rig, target):
    """Pretend the robot has turned to a heading and let the turn state notice"""
    rig.heading = target
    for _ in range(config.TURN_CONFIRM_STEPS + 1):
        rig.step(heading=target)


def test_opening_on_the_right_turns_right_after_the_pass_distance():
    """The right reading falls in a step: drive on PASS_DISTANCE_M, then turn right by 90 degrees"""
    rig = Rig("p")
    rig.run(6, right=config.RIGHT_TARGET_IR, advance=0.004)
    rig.run(4, right=NOTHING, advance=0.004)
    assert rig.follower.state == FollowerState.PASS_OPENING
    # the step that enters a state stops the wheels, the next one drives
    rig.step(right=NOTHING, advance=0.004)
    assert rig.last[0] > 0 and rig.last[1] > 0
    rig.step(right=NOTHING, advance=config.PASS_DISTANCE_M + 0.001)
    assert rig.follower.state == FollowerState.TURN
    finish_turn(rig, -math.pi / 2)
    assert rig.follower.state == FollowerState.FOLLOW
    assert rig.follower.nominal_rad == pytest.approx(-math.pi / 2)


def test_a_wall_that_slowly_drifts_out_of_reach_is_not_an_opening():
    """
    A reading that falls by about 1 count per step (1 cm/s away from the wall) must not start the right turn.
    An opening drops the reading from about the target to "nothing" within one step.
    """
    rig = Rig("p")
    rig.run(6, right=config.RIGHT_TARGET_IR, advance=0.004)
    for reading in range(int(config.RIGHT_TARGET_IR), 66, -1):
        rig.step(right=reading, advance=0.004)
    rig.run(10, right=NOTHING, advance=0.004)
    assert rig.follower.state == FollowerState.FOLLOW


def test_no_new_opening_right_after_a_manoeuvre():
    """After a turn the history is empty and SETTLE_DISTANCE_M must be driven before an opening counts"""
    rig = Rig("p")
    # wall ahead: turn left
    rig.run(2, front=150)
    finish_turn(rig, math.pi / 2)
    # no distance driven yet
    rig.run(8, right=NOTHING)
    assert rig.follower.state == FollowerState.FOLLOW


def test_wall_ahead_turns_left_and_a_dead_end_is_two_left_turns():
    """Front blocked: turn left 90 degrees. Blocked again (a dead end): another 90 degrees, so a U-turn"""
    rig = Rig("p")
    rig.run(2, right=config.RIGHT_TARGET_IR, front=150)
    assert rig.follower.state == FollowerState.TURN
    finish_turn(rig, math.pi / 2)
    assert rig.follower.nominal_rad == pytest.approx(math.pi / 2)
    rig.run(2, right=config.RIGHT_TARGET_IR, front=150)
    finish_turn(rig, math.pi)
    assert abs(rig.follower.nominal_rad) == pytest.approx(math.pi)


def test_dead_end_counts_one_turnaround():
    """Two front-blocked left turns with a short drive between them count as one dead-end turnaround"""
    rig = Rig("p")
    rig.run(2, right=config.RIGHT_TARGET_IR, front=150)
    finish_turn(rig, math.pi / 2)
    assert rig.follower.turnarounds == 0
    # 18 cm across the dead end
    rig.run(5, right=config.RIGHT_TARGET_IR, advance=0.036)
    rig.run(2, right=config.RIGHT_TARGET_IR, front=150)
    finish_turn(rig, math.pi)
    assert rig.follower.turnarounds == 1


def test_two_left_corners_far_apart_are_not_a_turnaround():
    """Left turns at two corners a wall length apart are normal corners, not a dead end"""
    rig = Rig("p")
    rig.run(2, right=config.RIGHT_TARGET_IR, front=150)
    finish_turn(rig, math.pi / 2)
    # 60 cm
    rig.run(20, right=config.RIGHT_TARGET_IR, advance=0.03)
    rig.run(2, right=config.RIGHT_TARGET_IR, front=150)
    finish_turn(rig, math.pi)
    assert rig.follower.turnarounds == 0


def test_front_blocked_at_an_angle_only_realigns():
    """A side wall seen by the front sensors while the heading is far off the corridor direction: no left turn"""
    rig = Rig("p")
    rig.run(3, right=config.RIGHT_TARGET_IR)
    rig.run(2, right=config.RIGHT_TARGET_IR, front=150, heading=-0.9)
    assert rig.follower.state == FollowerState.TURN
    finish_turn(rig, 0.0)
    assert rig.follower.nominal_rad == pytest.approx(0.0)


def test_hazard_is_a_u_turn_over_to_the_far_wall():
    """Hazard: back off, turn left, cross to the far wall, turn left again (heading reversed, on the other wall)"""
    rig = Rig("p")
    rig.run(3, right=config.RIGHT_TARGET_IR)
    rig.run(config.HAZARD_CONFIRM_STEPS, right=config.RIGHT_TARGET_IR, floor=HAZARD)
    assert rig.follower.state == FollowerState.BACK_OFF
    assert rig.follower.hazard_uturn
    rig.step(advance=-config.BACKOFF_DISTANCE_M - 0.001)
    assert rig.follower.state == FollowerState.TURN
    finish_turn(rig, math.pi / 2)
    assert rig.follower.state == FollowerState.CROSS
    # still crossing, even though the right wall is not there
    rig.run(5, advance=0.002)
    assert rig.follower.state == FollowerState.CROSS
    rig.step(front=150)
    assert rig.follower.state == FollowerState.TURN
    assert rig.follower.hazard_uturn
    finish_turn(rig, math.pi)
    assert rig.follower.state == FollowerState.FOLLOW
    assert not rig.follower.hazard_uturn
    assert abs(rig.follower.nominal_rad) == pytest.approx(math.pi)


def test_single_dark_floor_readings_are_not_a_hazard():
    """Fewer low floor readings in a row than HAZARD_CONFIRM_STEPS (a dip while accelerating) are ignored"""
    rig = Rig("p")
    rig.run(3, right=config.RIGHT_TARGET_IR)
    for _ in range(5):
        rig.run(config.HAZARD_CONFIRM_STEPS - 1, right=config.RIGHT_TARGET_IR, floor=HAZARD)
        rig.step(right=config.RIGHT_TARGET_IR)
    assert rig.follower.state == FollowerState.FOLLOW


def test_hazard_count_restarts_at_a_turn():
    """Low readings before a turn and after it are not "in a row", so they don't add up to a hazard"""
    rig = Rig("p")
    rig.run(3, right=config.RIGHT_TARGET_IR)
    rig.run(config.HAZARD_CONFIRM_STEPS - 2, right=config.RIGHT_TARGET_IR, floor=HAZARD)
    # one short of a hazard, then a wall
    rig.step(right=config.RIGHT_TARGET_IR, front=150, floor=HAZARD)
    assert rig.follower.state == FollowerState.TURN
    # the turn is done, the floor stays dark the whole time
    rig.heading = math.pi / 2
    for _ in range(config.TURN_CONFIRM_STEPS):
        rig.step(right=config.RIGHT_TARGET_IR, floor=HAZARD)
    assert rig.follower.state == FollowerState.FOLLOW
    # only the first low reading after the turn
    rig.step(right=config.RIGHT_TARGET_IR, floor=HAZARD)
    assert rig.follower.state == FollowerState.FOLLOW


def test_odometry_straight_line_along_heading():
    """Both wheels turning by the same angle move the estimate along the compass heading"""
    odo = wallfollow.Odometry(wallfollow.Pose(0.9, -0.3, 0.0))
    # first reading only sets the reference
    odo.update(5.0, 5.0, math.pi / 2)
    # 10 cm of wheel travel
    angle = 0.1 / wallfollow.WHEEL_RADIUS_M
    pose = odo.update(5.0 + angle, 5.0 + angle, math.pi / 2)
    assert pose.x == pytest.approx(0.9)
    assert pose.y == pytest.approx(-0.2)
    assert pose.heading == pytest.approx(math.pi / 2)
    assert odo.distance_m == pytest.approx(0.1)


def test_odometry_turn_in_place_does_not_move():
    """Wheels turning in opposite directions change the heading but not x and y"""
    odo = wallfollow.Odometry(wallfollow.Pose(0.0, 0.0, 0.0))
    odo.update(0.0, 0.0, 0.0)
    pose = odo.update(-1.0, 1.0, 0.5)
    assert (pose.x, pose.y) == pytest.approx((0.0, 0.0))
    assert pose.heading == pytest.approx(0.5)


def test_turning_is_a_left_turn_for_a_positive_error_and_always_ends():
    """A turn to a heading left of the robot spins it left, a turn that never arrives is stopped by the timeout"""
    rig = Rig("p")
    rig.run(2, front=150)
    # left wheel back, right wheel forward
    assert rig.last[0] < 0 < rig.last[1]
    for _ in range(int(config.MANOEUVRE_TIMEOUT_S / 0.032) + 5):
        # the compass never changes
        rig.step(heading=0.0)
    assert rig.follower.state == FollowerState.FOLLOW


def test_heading_from_compass_matches_the_values_measured_in_webots():
    """The compass vector is (0, 1) facing east, (1, 0) facing north, (0, -1) west (checked in Webots R2025a)"""
    assert wallfollow.heading_from_compass((0.0, 1.0, 0.0)) == pytest.approx(0.0)
    assert wallfollow.heading_from_compass((1.0, 0.0, 0.0)) == pytest.approx(math.pi / 2)
    assert wallfollow.heading_from_compass((-1.0, 0.0, 0.0)) == pytest.approx(-math.pi / 2)
    assert abs(wallfollow.heading_from_compass((0.0, -1.0, 0.0))) == pytest.approx(math.pi)


def test_config_thresholds_separate_the_measured_readings():
    """Each threshold lies between the readings it must tell apart (values measured in Webots, see the PR)"""
    cfg = config
    # nothing ... a wall 2 cm ahead
    assert 67 < cfg.FRONT_BLOCKED_IR < 116
    # hazard (about 390) ... floor (about 770)
    assert HAZARD < cfg.HAZARD_GS_BELOW < FLOOR
    # ... and below the dip when the robot accelerates hard
    assert cfg.HAZARD_GS_BELOW < ACCELERATION_DIP
    # an opening needs a drop
    assert cfg.RIGHT_LOST_IR < cfg.RIGHT_WAS_SEEN_IR
    assert 67 < cfg.RIGHT_LOST_IR and cfg.WALL_SEEN_IR > cfg.RIGHT_LOST_IR
    assert cfg.MODE in ("bang_bang", "p")
    assert cfg.CRUISE_SPEED_M_S / wallfollow.WHEEL_RADIUS_M < wallfollow.MAX_WHEEL_SPEED_RAD_S
