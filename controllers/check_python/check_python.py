"""Check which Python Webots uses and that project packages load."""

import sys

from controller import Robot

print("Python executable:", sys.executable)
print("Python version:", sys.version)

try:
    import numpy

    print("numpy OK:", numpy.__version__)
except ImportError:
    print("numpy NOT found -> Webots is using the wrong Python")

robot = Robot()
robot.step(32)  # one simulation step so the controller runs properly
