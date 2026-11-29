"""Webots side of the motion test controllers: devices in, wheel speeds out.

Purpose: reads the e-puck's IR sensors, floor sensors, compass and wheel encoders,
hands them to motion.WallFollower (controllers/scout/motion.py) and sets the wheel
motors. All decisions are in motion.py; this file only moves numbers between Webots and that logic.

Devices used (SPEC section 5): ps0-ps7, gs0-gs2, compass, left/right wheel motor and
wheel sensor. The true position is never read.

Controller arguments: the first one is the robot id from the world file ("1" or "2",
not used here). Any argument of the form NAME=VALUE overrides that name in config.py
for this run only, for example MODE=bang_bang or CRUISE_SPEED_M_S=0.06. This is how
the test runs vary the settings without editing config.py.
"""

import sys
from pathlib import Path
from types import ModuleType

from controller import Compass, DistanceSensor, Motor, PositionSensor, Robot  # pyright: ignore[reportMissingImports]
from controller.device import Device  # pyright: ignore[reportMissingImports]

# The wall follower lives in the scout controller's folder. Appended, not inserted, so
# that the test controller's own config.py is found before the scout's config.py.
sys.path.append(str(Path(__file__).resolve().parent.parent / "scout"))

from motion import (  # pyright: ignore[reportMissingImports]
    WHEEL_RADIUS_M,
    Sensors,
    WallFollower,
    apply_overrides,
    heading_from_compass,
)


def get_device[T: Device](robot: Robot, name: str, kind: type[T]) -> T:
    """Return a device by name, checking that it exists and has the right type.

    Args:
        robot: The Webots robot.
        name: Device name from SPEC section 5.
        kind: Expected device class, for example Compass.

    Returns:
        The device.

    Raises:
        RuntimeError: If the device is missing (failing at start-up beats a robot that ignores a sensor).
        TypeError: If the device exists but is of another type.
    """
    device = robot.getDevice(name)
    if device is None:
        raise RuntimeError(f"Device '{name}' not found on the robot")
    if not isinstance(device, kind):
        raise TypeError(f"Device '{name}' is not a {kind.__name__}")
    return device


def run(cfg: ModuleType, argv: list[str]) -> None:
    """Create the robot and run the control loop until the simulation ends.

    Args:
        cfg: The controller's config module.
        argv: sys.argv of the controller.
    """
    robot = Robot()
    time_step_ms = int(robot.getBasicTimeStep())
    applied = apply_overrides(cfg, argv[1:])
    name = robot.getName()

    ps = [get_device(robot, f"ps{i}", DistanceSensor) for i in range(8)]
    gs = [get_device(robot, f"gs{i}", DistanceSensor) for i in range(3)]
    compass = get_device(robot, "compass", Compass)
    wheel_sensors = [get_device(robot, f"{side} wheel sensor", PositionSensor) for side in ("left", "right")]
    motors = [get_device(robot, f"{side} wheel motor", Motor) for side in ("left", "right")]
    for device in (*ps, *gs, compass, *wheel_sensors):
        device.enable(time_step_ms)
    for motor in motors:
        motor.setPosition(float("inf"))  # velocity control
        motor.setVelocity(0.0)

    follower = WallFollower(cfg)
    print(f"[{name}] wall follower: mode={cfg.MODE} source={cfg.LATERAL_SOURCE} speed={cfg.CRUISE_SPEED_M_S} m/s"
          f" overrides={applied}", flush=True)
    travelled_m = 0.0
    last_angles: list[float] | None = None
    shown_events = 0
    # robot.step() returns -1 when Webots stops the simulation.
    while robot.step(time_step_ms) != -1:
        angles = [sensor.getValue() for sensor in wheel_sensors]
        if last_angles is not None:
            travelled_m += WHEEL_RADIUS_M * (angles[0] - last_angles[0] + angles[1] - last_angles[1]) / 2
        last_angles = angles
        sensors = Sensors(
            t_s=robot.getTime(),
            ps=tuple(device.getValue() for device in ps),
            gs=tuple(device.getValue() for device in gs),
            heading_rad=heading_from_compass(compass.getValues()),
            travelled_m=travelled_m,
        )
        left, right = follower.update(sensors)
        motors[0].setVelocity(left)
        motors[1].setVelocity(right)
        for event in follower.events[shown_events:]:
            print(f"[{name}] {event}", flush=True)
        shown_events = len(follower.events)
