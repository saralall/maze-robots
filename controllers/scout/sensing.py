"""Webots side of the scout's sensors: device lookup and one reading per step.

Purpose: finds and enables the IR distance sensors, floor sensors, compass and
wheel encoders, and packs their values into the `motion.Sensors` record that the
wall follower reads. All decisions are made elsewhere (motion.py, states.py);
this module only moves numbers out of Webots.

Devices used (SPEC §5): ps0-ps7 (IR), gs0-gs2 (floor), compass, and the
"left wheel sensor" / "right wheel sensor" encoders. The true position is never read.

The hazard check itself is in motion.WallFollower, which needs several low floor
readings in a row (config.HAZARD_CONFIRM_STEPS), so this module has no separate
on_hazard() function.
"""

from controller import Compass, DistanceSensor, PositionSensor, Robot  # pyright: ignore[reportMissingImports]
from controller.device import Device  # pyright: ignore[reportMissingImports]

from motion import Sensors, heading_from_compass


def get_device[T: Device](robot: Robot, name: str, kind: type[T]) -> T:
    """Return a device by name, checking that it exists and has the right type.

    Args:
        robot: The Webots robot.
        name: Device name from SPEC §5.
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


class SensorReader:
    """Holds the sensor devices and reads them once per step."""

    def __init__(self, robot: Robot, time_step_ms: int) -> None:
        """Find and enable every sensor the motion layer needs.

        Args:
            robot: The Webots robot.
            time_step_ms: Simulation time step in milliseconds; each sensor gives a
                new value at this rate.
        """
        self.ps = [get_device(robot, f"ps{i}", DistanceSensor) for i in range(8)]
        self.gs = [get_device(robot, f"gs{i}", DistanceSensor) for i in range(3)]
        self.compass = get_device(robot, "compass", Compass)
        self.wheels = [get_device(robot, f"{side} wheel sensor", PositionSensor) for side in ("left", "right")]
        for device in (*self.ps, *self.gs, self.compass, *self.wheels):
            device.enable(time_step_ms)

    def encoders_rad(self) -> tuple[float, float]:
        """Return the total angle each wheel has turned, (left, right) in radians."""
        return self.wheels[0].getValue(), self.wheels[1].getValue()

    def heading_rad(self) -> float:
        """Return the compass heading in radians, counter-clockwise from east."""
        return heading_from_compass(self.compass.getValues())

    def read(self, t_s: float, travelled_m: float) -> Sensors:
        """Read all sensors for the wall follower.

        Args:
            t_s: Simulation time in seconds.
            travelled_m: Signed path length driven so far in metres (from odometry).

        Returns:
            The readings of this step.
        """
        return Sensors(
            t_s=t_s,
            ps=tuple(device.getValue() for device in self.ps),
            gs=tuple(device.getValue() for device in self.gs),
            heading_rad=self.heading_rad(),
            travelled_m=travelled_m,
        )
