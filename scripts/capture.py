"""Take screenshots of a maze run with the demo visuals on, for checks and the report.

Builds the same temporary world as a batch experiment (run_experiments.build_world
with the visuals on), adds the capture controller (controllers/capture/), and runs
Webots with rendering. By default Webots runs on a virtual screen (xvfb-run), so no
window opens; it then renders on the CPU, which is slow. So keep checks short:

    # framing, signs and overlay size: one still frame per maze at t = 1 s (~20 s each)
    uv run python scripts/capture.py --layouts maze_a maze_b maze_c --times 1 --worst-overlay
    # trails: one maze, 25 s of driving (~2-3 min)
    uv run python scripts/capture.py --layouts maze_c --times 25
    # close-up of robot 1 at a survivor report
    uv run python scripts/capture.py --layouts maze_a --times 9,10 --follow 1

The mazes run one after another: in parallel, CPU rendering made every run slower.
Images go to results/screens/<layout>/ (git-ignored). The run's own logs are deleted
afterwards, so a capture never mixes with the experiment results.
Devices used: none (it only starts Webots).
"""

import argparse
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import run_experiments

ROOT = Path(__file__).resolve().parents[1]
RESULTS_DIR = ROOT / "results"
SCREENS_DIR = RESULTS_DIR / "screens"
# A seed no experiment uses, so the run id (e.g. maze_a-T3-99) is never a real run.
CAPTURE_SEED = 99
# Labels belong to the controller that draws them, so the supervisor's own overlay
# would show through the capture's worst-case text. Placing it this far down (as a
# fraction of the view height) puts it outside the view.
OFF_SCREEN_Y = 5
WALL_LIMIT_S = 1800  # safety limit per maze in real seconds
WEBOTS_FLAGS = ["--batch", "--mode=fast", "--stdout", "--stderr"]


def capture_robot(out_dir: Path, times: str, top_height_m: float, follow: int, worst: bool) -> str:
    """Return the Webots text of the capture robot (a Supervisor without a body).

    Args:
        out_dir: Folder for the images.
        times: Capture times in simulated seconds, comma separated.
        top_height_m: Height of the extra top view in metres, 0 for none.
        follow: Robot id the camera follows, 0 for the default view.
        worst: Show the worst-case overlay text.

    Returns:
        A Robot node.
    """
    args = " ".join(f'"{a}"' for a in (out_dir, times, top_height_m, follow, int(worst)))
    return f'Robot {{\n  name "capture"\n  controller "capture"\n  supervisor TRUE\n  controllerArgs [ {args} ]\n}}\n'


def capture_world(text: str, robot: str, worst: bool) -> str:
    """Add the capture robot to a run world, and move the supervisor's label out of view if needed.

    Args:
        text: The world built by run_experiments.build_world.
        robot: The capture robot node (capture_robot()).
        worst: The capture draws the overlay itself, so the supervisor must not.

    Returns:
        The new world text.
    """
    if worst:
        line = run_experiments.SUPERVISOR_LINE + "\n  controllerArgs [\n"
        if line not in text:
            raise ValueError("the world has no supervisor arguments")
        text = text.replace(line, f'{line}    "LABEL_Y={OFF_SCREEN_Y}"\n', 1)
    return text + "\n" + robot


def webots_command(world: Path, screen: str, window: bool) -> list[str]:
    """Return the command that runs Webots on a world, on a virtual screen unless window is set.

    Args:
        world: The world file.
        screen: Virtual screen size, e.g. "1920x1080".
        window: Use the real display instead of a virtual screen.

    Returns:
        The command as a list of words.
    """
    webots = [shutil.which("webots") or "webots", *WEBOTS_FLAGS, str(world)]
    if window:
        return webots
    return ["xvfb-run", "-a", "-s", f"-screen 0 {screen}x24", *webots]


def capture(layout: str, args: argparse.Namespace) -> Path:
    """Run one maze and save its screenshots.

    Args:
        layout: Maze name, e.g. "maze_a".
        args: The parsed command line.

    Returns:
        The folder with the images.
    """
    out_dir = (args.out / layout).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    for old in out_dir.glob("*.jpg"):  # so the folder shows only this capture
        old.unlink()
    with tempfile.TemporaryDirectory(prefix="capture_") as tmp:
        project = Path(tmp)
        (project / "controllers").mkdir()
        for controller in (ROOT / "controllers").iterdir():
            (project / "controllers" / controller.name).symlink_to(controller)
        (project / "worlds").mkdir()
        world = run_experiments.build_world(layout, args.setup, CAPTURE_SEED, project, visuals=True)
        robot = capture_robot(out_dir, args.times, args.top, args.follow, args.worst_overlay)
        world.write_text(capture_world(world.read_text(encoding="utf-8"), robot, args.worst_overlay), encoding="utf-8")
        # Webots' Qt needs X11 (xcb), also on a Wayland desktop.
        env = {**os.environ, "QT_QPA_PLATFORM": "xcb"}
        subprocess.run(webots_command(world, args.screen, args.window), env=env, timeout=WALL_LIMIT_S,
                       capture_output=True, check=False)
    run_id = run_experiments.run_id_for(layout, args.setup, CAPTURE_SEED)
    for log in RESULTS_DIR.glob(f"*{run_id}*"):
        log.unlink()
    return out_dir


def main(argv: list[str]) -> int:
    """Command line entry point; returns the process exit code."""
    parser = argparse.ArgumentParser(description="Screenshots of maze runs with the demo visuals on.")
    parser.add_argument("--layouts", nargs="+", default=["maze_a"], choices=run_experiments.LAYOUTS)
    parser.add_argument("--setup", default="T3", choices=run_experiments.SETUPS, help="run setup (default T3)")
    parser.add_argument("--times", default="1", help="simulated seconds, comma separated (default 1)")
    parser.add_argument("--top", type=float, default=0.0, metavar="METRES",
                        help="also save a straight-down view from this height (0 = none)")
    parser.add_argument("--follow", type=int, default=0, choices=[0, 1, 2], help="close-up of this robot")
    parser.add_argument("--worst-overlay", action="store_true", help="show the longest real overlay text")
    # The image size is the size of Webots' 3D view, which comes from the window layout
    # Webots saved last time (its side panels included), not from the screen size.
    parser.add_argument("--screen", default="1280x720", help="virtual screen size (default 1280x720); "
                        "must be at least as large as the saved Webots window")
    parser.add_argument("--window", action="store_true", help="use the real display instead of xvfb-run")
    parser.add_argument("--out", type=Path, default=SCREENS_DIR, help="output folder (default results/screens)")
    args = parser.parse_args(argv)
    missing = []
    for layout in args.layouts:  # one after another, never in parallel
        out_dir = capture(layout, args)
        images = sorted(p.name for p in out_dir.glob("*.jpg"))
        print(f"{layout}: {', '.join(images) or 'no images'} in {out_dir}")
        if not images:
            missing.append(layout)
    # Webots' own output is hidden, so a failed run only shows as missing images:
    # a non-zero exit code makes that visible to scripts and to the user.
    if missing:
        print(f"no images for {', '.join(missing)}: run with --window to see Webots' errors", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
