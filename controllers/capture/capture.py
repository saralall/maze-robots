"""Capture controller: saves screenshots of the 3D view at given times, then quits Webots.

Added to a temporary world by scripts/capture.py only. A Supervisor that only moves
the viewer's camera (Viewpoint) and writes images; the robots get nothing from it.
Arguments: output folder, times (s, comma separated), top-view height (m, 0 = none),
robot id to follow (0 = none), 1 to draw the worst-case overlay.
"""

import sys
from pathlib import Path

import views
from controller import Supervisor  # pyright: ignore[reportMissingImports]  # ships with Webots

JPEG_QUALITY = 95


def find_viewpoint(supervisor):
    """The world's Viewpoint node, which has no DEF name."""
    root = supervisor.getRoot().getField("children")
    nodes = (root.getMFNode(i) for i in range(root.getCount()))
    return next(node for node in nodes if node.getTypeName() == "Viewpoint")


def main() -> None:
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
            # Webots must draw one frame from the new camera pose before it can be saved.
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
