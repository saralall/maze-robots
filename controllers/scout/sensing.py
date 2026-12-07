import random

from controller import Compass, DistanceSensor, PositionSensor

import config
from motion import Sensors, heading_from_compass, wrap_angle


def get_device(robot, name, device_class):
    """Return a device by name, fail at start-up if it is missing or of another type"""
    device = robot.getDevice(name)
    if device is None:
        raise RuntimeError(f"Device '{name}' not found on the robot")
    if not isinstance(device, device_class):
        raise TypeError(f"Device '{name}' is not a {device_class.__name__}")
    return device


class SensorReader:
    """
    Reads the IR (ps0-ps7), floor (gs0-gs2), compass and wheel encoder devices once per step.

    Extra noise can be added here to act more like a real robot (config NOISE_*, 0 = off).
    Encoder errors add up over the steps, like a real encoder that miscounts now and then.
    """

    def __init__(self, robot, time_step_ms, noise_seed=0):
        self.ps = [get_device(robot, f"ps{i}", DistanceSensor) for i in range(8)]
        self.gs = [get_device(robot, f"gs{i}", DistanceSensor) for i in range(3)]
        self.compass = get_device(robot, "compass", Compass)
        self.wheels = [get_device(robot, f"{side} wheel sensor", PositionSensor) for side in ("left", "right")]
        for device in self.ps + self.gs + self.wheels:
            device.enable(time_step_ms)
        self.compass.enable(time_step_ms)
        self.rng = random.Random(noise_seed)
        self.enc_error_rad = [0.0, 0.0]

    def encoders_rad(self):
        """Total angle each wheel has turned, (left, right) in radians, the right wheel may read slightly too long"""
        for i in (0, 1):
            self.enc_error_rad[i] += self.rng.gauss(0.0, config.NOISE_ENC_STD_RAD)
        left = self.wheels[0].getValue() + self.enc_error_rad[0]
        right = self.wheels[1].getValue() * (1.0 + config.WHEEL_SCALE_ERROR) + self.enc_error_rad[1]
        return left, right

    def heading_rad(self):
        """Compass heading in radians, counter-clockwise from east, with bias and noise if set"""
        heading = heading_from_compass(self.compass.getValues())
        return wrap_angle(heading + config.COMPASS_BIAS_RAD + self.rng.gauss(0.0, config.COMPASS_NOISE_STD_RAD))

    def read(self, t_s, travelled_m):
        return Sensors(
            t_s=t_s,
            ps=tuple(self.noisy_ir(device.getValue()) for device in self.ps),
            gs=tuple(device.getValue() for device in self.gs),
            heading_rad=self.heading_rad(),
            travelled_m=travelled_m,
        )

    def noisy_ir(self, value):
        return value * (1.0 + self.rng.gauss(0.0, config.IR_NOISE_REL))
