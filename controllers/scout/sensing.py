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

For the robustness experiment (N1-N4) it can add extra sensor noise, set in
config.py (all 0 by default). A noise value of 0 draws no random number, so the
default runs are unchanged.
"""

import random

from controller import Compass, DistanceSensor, PositionSensor, Robot  # pyright: ignore[reportMissingImports]
from controller.device import Device  # pyright: ignore[reportMissingImports]

import config
from motion import Sensors, heading_from_compass, wrap_angle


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

    def __init__(self, robot: Robot, time_step_ms: int, noise_seed: int = 0) -> None:
        """Find and enable every sensor the motion layer needs.

        Args:
            robot: The Webots robot.
            time_step_ms: Simulation time step in milliseconds; each sensor gives a
                new value at this rate.
            noise_seed: Seed of the extra sensor noise (config NOISE_* values), so a
                run with noise can be repeated exactly.
        """
        self.ps = [get_device(robot, f"ps{i}", DistanceSensor) for i in range(8)]
        self.gs = [get_device(robot, f"gs{i}", DistanceSensor) for i in range(3)]
        self.compass = get_device(robot, "compass", Compass)
        self.wheels = [get_device(robot, f"{side} wheel sensor", PositionSensor) for side in ("left", "right")]
        for device in (*self.ps, *self.gs, self.compass, *self.wheels):
            device.enable(time_step_ms)
        self.rng = random.Random(noise_seed)
        # Encoder noise is added to each step's angle change and summed up, like a
        # real encoder that miscounts now and then; these hold the noisy totals.
        self.raw_rad = [0.0, 0.0]
        self.noisy_rad = [0.0, 0.0]

    def encoders_rad(self) -> tuple[float, float]:
        """Return the total angle each wheel has turned, (left, right) in radians.

        With config.NOISE_ENC_STD_RAD or config.WHEEL_SCALE_ERROR above 0 the values
        carry the extra noise: the right wheel's change is scaled (a wheel that is
        slightly larger than assumed) and each change gets a random error.
        """
        raw = (self.wheels[0].getValue(), self.wheels[1].getValue())
        if config.NOISE_ENC_STD_RAD <= 0 and config.WHEEL_SCALE_ERROR == 0:
            return raw
        for i in (0, 1):
            delta = raw[i] - self.raw_rad[i]
            self.raw_rad[i] = raw[i]
            if i == 1:
                delta *= 1.0 + config.WHEEL_SCALE_ERROR
            if config.NOISE_ENC_STD_RAD > 0:
                delta += self.rng.gauss(0.0, config.NOISE_ENC_STD_RAD)
            self.noisy_rad[i] += delta
        return self.noisy_rad[0], self.noisy_rad[1]

    def heading_rad(self) -> float:
        """Return the compass heading in radians, counter-clockwise from east.

        Includes config.COMPASS_BIAS_RAD and, if config.COMPASS_NOISE_STD_RAD is above
        0, a random error; the result stays within -pi..pi.
        """
        heading = heading_from_compass(self.compass.getValues())
        if config.COMPASS_BIAS_RAD == 0 and config.COMPASS_NOISE_STD_RAD <= 0:
            return heading  # the default path, exactly as before
        heading += config.COMPASS_BIAS_RAD
        if config.COMPASS_NOISE_STD_RAD > 0:
            heading += self.rng.gauss(0.0, config.COMPASS_NOISE_STD_RAD)
        return wrap_angle(heading)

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
            ps=tuple(self.noisy_ir(device.getValue()) for device in self.ps),
            gs=tuple(device.getValue() for device in self.gs),
            heading_rad=self.heading_rad(),
            travelled_m=travelled_m,
        )

    def noisy_ir(self, value: float) -> float:
        """Return an IR reading with the extra relative noise (config.IR_NOISE_REL; 0 = unchanged)."""
        if config.IR_NOISE_REL <= 0:
            return value
        return value * (1.0 + self.rng.gauss(0.0, config.IR_NOISE_REL))
