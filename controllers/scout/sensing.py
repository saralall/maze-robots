"""Webots side of the scout's sensors: device lookup and one reading per step.

Devices: ps0-ps7 (IR), gs0-gs2 (floor), compass, left/right wheel sensors (encoders).
Optional extra noise for the robustness experiments (config NOISE_*; 0 = off).
"""

import random

from controller import Compass, DistanceSensor, PositionSensor, Robot  # pyright: ignore[reportMissingImports]
from controller.device import Device  # pyright: ignore[reportMissingImports]

import config
from motion import Sensors, heading_from_compass, wrap_angle


def get_device[T: Device](robot: Robot, name: str, kind: type[T]) -> T:
    """Return a device by name; fail at start-up if it is missing or of another type."""
    device = robot.getDevice(name)
    if device is None:
        raise RuntimeError(f"Device '{name}' not found on the robot")
    if not isinstance(device, kind):
        raise TypeError(f"Device '{name}' is not a {kind.__name__}")
    return device


class SensorReader:
    def __init__(self, robot: Robot, time_step_ms: int, noise_seed: int = 0) -> None:
        self.ps = [get_device(robot, f"ps{i}", DistanceSensor) for i in range(8)]
        self.gs = [get_device(robot, f"gs{i}", DistanceSensor) for i in range(3)]
        self.compass = get_device(robot, "compass", Compass)
        self.wheels = [get_device(robot, f"{side} wheel sensor", PositionSensor) for side in ("left", "right")]
        for device in (*self.ps, *self.gs, self.compass, *self.wheels):
            device.enable(time_step_ms)
        self.rng = random.Random(noise_seed)
        # Encoder noise is added to each step's angle change and summed up, like a real
        # encoder that miscounts now and then.
        self.raw_rad = [0.0, 0.0]
        self.noisy_rad = [0.0, 0.0]

    def encoders_rad(self) -> tuple[float, float]:
        """Total angle each wheel has turned, (left, right) in radians, with the extra noise if set."""
        raw = (self.wheels[0].getValue(), self.wheels[1].getValue())
        # No random draw when the noise is 0, so default runs stay identical.
        if config.NOISE_ENC_STD_RAD <= 0 and config.WHEEL_SCALE_ERROR == 0:
            return raw
        for i in (0, 1):
            delta = raw[i] - self.raw_rad[i]
            self.raw_rad[i] = raw[i]
            if i == 1:
                delta *= 1.0 + config.WHEEL_SCALE_ERROR  # a right wheel slightly larger than assumed
            if config.NOISE_ENC_STD_RAD > 0:
                delta += self.rng.gauss(0.0, config.NOISE_ENC_STD_RAD)
            self.noisy_rad[i] += delta
        return self.noisy_rad[0], self.noisy_rad[1]

    def heading_rad(self) -> float:
        """Compass heading in radians, counter-clockwise from east, with bias and noise if set."""
        heading = heading_from_compass(self.compass.getValues())
        if config.COMPASS_BIAS_RAD == 0 and config.COMPASS_NOISE_STD_RAD <= 0:
            return heading
        heading += config.COMPASS_BIAS_RAD
        if config.COMPASS_NOISE_STD_RAD > 0:
            heading += self.rng.gauss(0.0, config.COMPASS_NOISE_STD_RAD)
        return wrap_angle(heading)

    def read(self, t_s: float, travelled_m: float) -> Sensors:
        return Sensors(
            t_s=t_s,
            ps=tuple(self.noisy_ir(device.getValue()) for device in self.ps),
            gs=tuple(device.getValue() for device in self.gs),
            heading_rad=self.heading_rad(),
            travelled_m=travelled_m,
        )

    def noisy_ir(self, value: float) -> float:
        if config.IR_NOISE_REL <= 0:
            return value
        return value * (1.0 + self.rng.gauss(0.0, config.IR_NOISE_REL))
