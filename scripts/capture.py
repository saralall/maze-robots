"""Screenshots of a maze run with the demo visuals on, for checks and the report.

Builds the run world (run_experiments.build_world with visuals), adds the capture
controller (controllers/capture/) and runs Webots on a virtual screen (xvfb-run).
CPU rendering there is slow, so keep captures short:

    uv run python scripts/capture.py --layouts maze_a maze_b maze_c --times 1 --worst-overlay
    uv run python scripts/capture.py --layouts maze_c --times 25 --top 3
    uv run python scripts/capture.py --layouts maze_a --times 9,10 --follow 1

Images go to results/screens/<layout>/ (git-ignored); the run's logs are deleted.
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
CAPTURE_SEED = 99  # no experiment uses it, so a capture never overwrites a real run's logs
# The capture draws the worst-case overlay itself; the supervisor's own label is moved this
# far down (a fraction of the view height), out of view, so the two don't overlap.
OFF_SCREEN_Y = 5
WALL_LIMIT_S = 1800
WEBOTS_FLAGS = ["--batch", "--mode=fast", "--stdout", "--stderr"]  # rendering stays on


def capture_robot(out_dir: Path, times: str, top_height_m: float, follow: int, worst: bool) -> str:
    """The capture robot node: a body-less Supervisor that gets its settings as controllerArgs."""
    args = " ".join(f'"{a}"' for a in (out_dir, times, top_height_m, follow, int(worst)))
    return f'Robot {{\n  name "capture"\n  controller "capture"\n  supervisor TRUE\n  controllerArgs [ {args} ]\n}}\n'


def capture_world(text: str, robot: str, worst: bool) -> str:
    """Add the capture robot to a run world and, for the worst-case overlay, hide the supervisor's label."""
    line = run_experiments.SUPERVISOR_LINE + "\n  controllerArgs [\n"
    if line not in text:
        raise ValueError("the world has no supervisor arguments")
    # A paused simulation never reaches the shots after the finish, so the end-of-run pause is off.
    supervisor_args = '    "PAUSE_WHEN_DONE=0"\n'
    if worst:
        supervisor_args += f'    "LABEL_Y={OFF_SCREEN_Y}"\n'
    return text.replace(line, line + supervisor_args, 1) + "\n" + robot


def webots_command(world: Path, screen: str, window: bool) -> list[str]:
    webots = [shutil.which("webots") or "webots", *WEBOTS_FLAGS, str(world)]
    if window:
        return webots
    return ["xvfb-run", "-a", "-s", f"-screen 0 {screen}x24", *webots]


def capture(layout: str, args: argparse.Namespace) -> Path:
    """Run one maze, save its screenshots and return their folder."""
    out_dir = (args.out / layout).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    for old in out_dir.glob("*.jpg"):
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
        env = {**os.environ, "QT_QPA_PLATFORM": "xcb"}  # Webots' Qt needs X11, also on Wayland
        command = webots_command(world, args.screen, args.window)
        subprocess.run(command, env=env, timeout=WALL_LIMIT_S, capture_output=True, check=False)
    run_id = run_experiments.run_id_for(layout, args.setup, CAPTURE_SEED)
    for log in RESULTS_DIR.glob(f"*{run_id}*"):
        log.unlink()
    return out_dir


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description="Screenshots of maze runs with the demo visuals on.")
    parser.add_argument("--layouts", nargs="+", default=["maze_a"], choices=run_experiments.LAYOUTS)
    parser.add_argument("--setup", default="T3R", choices=run_experiments.SETUPS)
    parser.add_argument("--times", default="1", help="simulated seconds, comma separated")
    parser.add_argument("--top", type=float, default=0.0, metavar="METRES", help="also a top view from this height")
    parser.add_argument("--follow", type=int, default=0, choices=[0, 1, 2], help="close-up of this robot")
    parser.add_argument("--worst-overlay", action="store_true", help="show the longest real overlay text")
    # The image size is Webots' 3D view in its saved window layout, so the screen must be at least that big.
    parser.add_argument("--screen", default="1280x720", help="virtual screen size")
    parser.add_argument("--window", action="store_true", help="use the real display instead of xvfb-run")
    parser.add_argument("--out", type=Path, default=SCREENS_DIR)
    args = parser.parse_args(argv)
    missing = []
    for layout in args.layouts:  # one after another: parallel CPU rendering slowed every run down
        out_dir = capture(layout, args)
        images = sorted(p.name for p in out_dir.glob("*.jpg"))
        print(f"{layout}: {', '.join(images) or 'no images'} in {out_dir}")
        if not images:
            missing.append(layout)
    # Webots' output is hidden, so a failed run only shows as missing images.
    if missing:
        print(f"no images for {', '.join(missing)}: run with --window to see Webots' errors", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
