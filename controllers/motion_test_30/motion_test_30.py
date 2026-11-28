"""Wall-following test controller for the 30 cm wall-hugging plan.

Purpose: a small reactive controller (no map, no junction logic) used to decide
between the 30 cm and the 12.5 cm corridor plan. It is separate from the scout
controller. The decision logic is in controllers/motion_common/wallfollow.py and the
numbers are in config.py next to this file.

Devices used: ps0-ps7, gs0-gs2, compass, wheel motors and wheel sensors (through
controllers/motion_common/runner.py).

Usage: set the robot's controller to "motion_test_30" in a worlds/dev_*_30.wbt world
(for quick tests only, and close Webots without saving). Settings can be overridden
for one run with controllerArgs, e.g. ["1", "MODE=p", "CRUISE_SPEED_M_S=0.06"].
"""

import sys
from pathlib import Path

# The shared logic lives in a sibling folder; Webots only puts this folder on the path.
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "motion_common"))

from runner import run  # type: ignore[import-not-found]  # pyright: ignore[reportMissingImports]

import config

if __name__ == "__main__":
    run(config, sys.argv)
