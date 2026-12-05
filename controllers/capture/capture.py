"""Capture controller: saves screenshots of the 3D view at given times, then quits Webots.

Purpose: checking the demo visuals quickly and making report images. It is added
to a temporary world by scripts/capture.py only; the maze worlds never contain it.
It is a Supervisor, but it only moves the viewer's camera (the Viewpoint) and
writes images; the robots never get anything from it.
Devices used: none (Supervisor functions only).

Controller arguments (all given by scripts/capture.py):
    1. output folder
    2. capture times in simulated seconds, comma separated, e.g. "1,20"
    3. top view height in metres, or 0 for no top view
    4. id of the robot to follow (close-up), or 0 for the default view
    5. 1 to show the worst-case overlay text (scripts/capture.py then moves the
       supervisor's own label out of view)
"""

import sys
from pathlib import Path

import views
from controller import Supervisor  # pyright: ignore[reportMissingImports]  # ships with Webots

JPEG_QUALITY = 95


def find_viewpoint(supervisor):  # returns a Webots Node
    """Return the world's Viewpoint node (the camera of the 3D view); it has no DEF name.

    Args:
        supervisor: The Webots Supervisor.

    Returns:
        The Viewpoint node.
    """
    root = supervisor.getRoot().getField("children")
    nodes = (root.getMFNode(i) for i in range(root.getCount()))
    return next(node for node in nodes if node.getTypeName() == "Viewpoint")


def main() -> None:
    """Run until every screenshot is saved, then quit the simulation."""
    out_dir = Path(sys.argv[1])
    pending = [float(t) for t in sys.argv[2].split(",")]
    top_height_m, follow_id, worst = float(sys.argv[3]), int(sys.argv[4]), sys.argv[5] == "1"
    supervisor = Supervisor()
    time_step_ms = int(supervisor.getBasicTimeStep())
    viewpoint = find_viewpoint(supervisor)
    position, orientation = viewpoint.getField("position"), viewpoint.getField("orientation")
    followed = supervisor.getFromDef(f"ROBOT_{follow_id}") if follow_id else None

    while supervisor.step(time_step_ms) != -1 and pending:
        if worst:
            views.visuals.draw_overlay(supervisor, views.worst_overlay_lines())
        if followed is not None:
            x_m, y_m = followed.getPosition()[:2]
            pose = views.follow_view((x_m, y_m))
            position.setSFVec3f(pose[0])
            orientation.setSFRotation(pose[1])
        if supervisor.getTime() + 1e-9 < pending[0]:
            continue
        name = f"t{pending.pop(0):05.1f}"
        supervisor.exportImage(str(out_dir / f"{name}_view.jpg"), JPEG_QUALITY)
        if top_height_m > 0:
            # Move the camera, let Webots draw one frame from there, save, move back.
            saved = position.getSFVec3f(), orientation.getSFRotation()
            top = views.top_view(top_height_m)
            position.setSFVec3f(top[0])
            orientation.setSFRotation(top[1])
            supervisor.step(time_step_ms)
            supervisor.exportImage(str(out_dir / f"{name}_top.jpg"), JPEG_QUALITY)
            position.setSFVec3f(saved[0])
            orientation.setSFRotation(saved[1])
    supervisor.simulationQuit(0)


if __name__ == "__main__":
    main()
