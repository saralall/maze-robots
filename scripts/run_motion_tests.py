"""Run the wall-following test controllers in the dev worlds and print a results table.

Purpose: the go/no-go test between the 30 cm and the 12.5 cm corridor plan needs many
short, identical runs (3 runs per world and mode). This script automates them: for
every run it makes a temporary copy of the world with the test controller set (the
files in worlds/ are never touched), runs Webots in fast mode until the supervisor's
log covers the same simulated time for every run (299 s, just under the logger's
300 s limit), and judges the true-pose log with analysis/motion_runs.py. A run that
is cut off by the safety time limit before that is reported as INCOMPLETE, not FAIL.

With --mazes it runs the final mazes instead (the 30 cm controller, mode P unless
--modes says otherwise): a "solo" run with robot 1 alone (robot 2 is taken out of the
world copy), which must drive the full right-hand round trip from entrance A to B and
back, and a "pair" run with both robots, which measures when each robot first reaches
the other entrance (see judge_maze in analysis/motion_runs.py).

Each run gets its own random seed (the e-puck sensors have noise), its own world name
and so its own log file results/true_run_<...>.csv, so runs never mix.

Devices used: none. It starts Webots as a separate program (it must be on the PATH) and
never runs inside Webots.

Usage:
    uv run python scripts/run_motion_tests.py                       # the whole matrix
    uv run python scripts/run_motion_tests.py --worlds dev_corners_30 --modes p --runs 1
    uv run python scripts/run_motion_tests.py --worlds dev_corridor_30 --set CRUISE_SPEED_M_S=0.06
    uv run python scripts/run_motion_tests.py --worlds dev_corridor_30 --sweep CRUISE_SPEED_M_S=0.04,0.06,0.08
    uv run python scripts/run_motion_tests.py --mazes maze_a maze_b maze_c --runs 1
"""

import argparse
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "analysis"))

import motion_runs  # pyright: ignore[reportMissingImports]  # found via the sys.path line above

RESULTS_DIR = ROOT / "results"
FINAL_MAZES = ("maze_a", "maze_b", "maze_c")
MAZE_RUNS = ("solo", "pair")
MAZE_CONTROLLER = "motion_test_30"  # the final mazes have 30 cm corridors
CONTROLLER_FOR_WIDTH = {"30": "motion_test_30", "12": "motion_test_12"}
MODES = ("bang_bang", "p")
# Webots flags: no window content, as fast as possible.
WEBOTS_FLAGS = ("--batch", "--mode=fast", "--no-rendering", "--minimize", "--stdout", "--stderr")
FIRST_PORT = 2000  # each parallel Webots needs its own port
# The robot nodes in the generated worlds look like this (see scripts/gen_maze.py); the
# controller is "scout" in the mazes and "<none>" in the dev worlds.
ROBOT_ARGS = re.compile(r'controller "[^"]+"\n  controllerArgs \[\n    "(\d)"\n  \]')
EVENT_LINE = re.compile(r"\] t=")
POLL_INTERVAL_S = 0.5  # how often the log is checked while Webots runs
LOG_TAIL_BYTES = 400  # enough to hold the last row of the log


def build_world(
    world: str, controller: str, overrides: list[str], seed: int, tag: str, project: Path, solo: bool = False
) -> Path:
    """Write a temporary copy of a world that runs a test controller.

    Args:
        world: World name, for example "dev_corners_30" or "maze_a".
        controller: Controller folder name, for example "motion_test_30".
        overrides: NAME=VALUE settings that replace values in the controller's config.py.
        seed: Random seed of the simulation (changes the sensor noise).
        tag: Unique name of this run; also the world's file name and so the log's name.
        project: Temporary Webots project folder (its controllers/ is a link to the real one).
        solo: Take robot 2 out of the world, so robot 1 drives alone.

    Returns:
        Path of the world file.
    """
    text = (ROOT / "worlds" / f"{world}.wbt").read_text(encoding="utf-8")
    if solo:
        head, found, tail = text.partition("DEF ROBOT_2 E-puck {")
        if not found:
            raise ValueError(f"{world} has no robot 2")
        text = head + tail.split("\n}\n", 1)[1]  # the robot node ends with a "}" line

    def set_controller(match: re.Match[str]) -> str:
        args = "".join(f'    "{a}"\n' for a in [match.group(1), *overrides])
        return f'controller "{controller}"\n  controllerArgs [\n{args}  ]'

    text, n_robots = ROBOT_ARGS.subn(set_controller, text)
    if n_robots == 0:
        raise ValueError(f"{world} has no robot node with a robot id argument")
    old_info = "WorldInfo {\n  basicTimeStep"
    if old_info not in text:
        raise ValueError("unexpected WorldInfo in the world file")
    text = text.replace(old_info, f"WorldInfo {{\n  randomSeed {seed}\n  basicTimeStep", 1)
    path = project / "worlds" / f"{tag}.wbt"
    path.write_text(text, encoding="utf-8")
    return path


def last_logged_time(log: Path) -> float:
    """Simulated time of the last row of a supervisor log.

    Args:
        log: results/true_<world>.csv (may not exist yet).

    Returns:
        Seconds, or 0.0 if the file is missing or has no complete row yet.
    """
    try:
        with log.open("rb") as file:
            file.seek(0, os.SEEK_END)
            file.seek(max(file.tell() - LOG_TAIL_BYTES, 0))
            last = file.read().decode("utf-8", errors="ignore").splitlines()[-1]
        return float(last.split(",")[1])
    except (OSError, IndexError, ValueError):
        return 0.0


def run_webots(world_path: Path, log: Path, sim_seconds: float, max_wall_seconds: float, port: int) -> list[str]:
    """Run Webots on a world until the log covers a simulated time, and return its output.

    Args:
        world_path: The world file.
        log: The supervisor log this run writes, watched for the simulated time.
        sim_seconds: Stop when the log reaches this simulated time.
        max_wall_seconds: Safety limit in real seconds.
        port: Webots port (must differ between parallel runs).

    Returns:
        The output lines (the controllers print their state changes).
    """
    webots = shutil.which("webots")
    if webots is None:
        raise SystemExit("webots is not on the PATH (see README, section 1)")
    process = subprocess.Popen(
        [webots, *WEBOTS_FLAGS, f"--port={port}", str(world_path)],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True,
    )
    started = time.monotonic()
    while process.poll() is None:
        if last_logged_time(log) >= sim_seconds or time.monotonic() - started > max_wall_seconds:
            os.killpg(process.pid, signal.SIGKILL)  # kills the launcher and the real Webots process
            break
        time.sleep(POLL_INTERVAL_S)
    output, _ = process.communicate()
    return [line for line in output.splitlines() if "Fontconfig" not in line]


def one_run(job: dict) -> dict:
    """Run and judge one simulation (called from a worker thread).

    Args:
        job: world, mode, seed, overrides, wall_seconds, port, project and tag.

    Returns:
        The job plus "result" (a RunResult), "events" (controller log lines) and "sim_s".
    """
    controller = CONTROLLER_FOR_WIDTH[job["world"].rsplit("_", 1)[1]]
    overrides = [f"MODE={job['mode']}", *job["overrides"]]
    log = RESULTS_DIR / f"true_{job['tag']}.csv"
    log.unlink(missing_ok=True)  # one log per run, so nothing is mixed
    world_path = build_world(job["world"], controller, overrides, job["seed"], job["tag"], job["project"])
    lines = run_webots(world_path, log, job["sim_seconds"], job["wall_seconds"], job["port"])
    poses_1 = motion_runs.load_run(log, 1)
    poses_2 = motion_runs.load_run(log, 2) or None
    result = motion_runs.judge(job["world"], poses_1, poses_2)
    simulated = poses_1[-1][0] if poses_1 else 0.0
    # A run stopped by the safety limit before the planned time says nothing about the robot.
    incomplete = not result.passed and simulated < job["sim_seconds"] - 1.0
    errors = [ln for ln in lines if re.search(r"error|Traceback|Exception", ln, re.IGNORECASE) and "port" not in ln.lower()]
    return {**job, "result": result, "sim_s": simulated, "incomplete": incomplete,
            "events": [ln for ln in lines if EVENT_LINE.search(ln)], "errors": errors}


def one_maze_run(job: dict) -> dict:
    """Run and judge one simulation in a final maze (called from a worker thread).

    Args:
        job: world, kind ("solo" or "pair"), mode, seed, overrides, wall_seconds, port,
            project and tag.

    Returns:
        The job plus "result" (a MazeResult), "events" and "errors".
    """
    overrides = [f"MODE={job['mode']}", *job["overrides"]]
    log = RESULTS_DIR / f"true_{job['tag']}.csv"
    log.unlink(missing_ok=True)
    solo = job["kind"] == "solo"
    world_path = build_world(job["world"], MAZE_CONTROLLER, overrides, job["seed"], job["tag"], job["project"], solo)
    lines = run_webots(world_path, log, job["sim_seconds"], job["wall_seconds"], job["port"])
    layout = motion_runs.load_maze_layout(job["world"])
    poses_2 = None if solo else motion_runs.load_run(log, 2)
    result = motion_runs.judge_maze(layout, motion_runs.load_run(log, 1), poses_2)
    errors = [ln for ln in lines if re.search(r"error|Traceback|Exception", ln, re.IGNORECASE) and "port" not in ln.lower()]
    return {**job, "result": result, "events": [ln for ln in lines if EVENT_LINE.search(ln)], "errors": errors}


def format_maze_row(run: dict) -> str:
    """One markdown table row for a finished maze run."""
    r = run["result"]
    cell = lambda v, fmt: "-" if v is None else format(v, fmt)
    return (
        f"| {run['world']} | {run['kind']} | {run['mode']} {' '.join(run['overrides'])} | {run['seed']} | "
        f"{'PASS' if r.passed else 'FAIL'} | {cell(r.r1_at_b_s, '.0f')} | {cell(r.r1_back_s, '.0f')} | "
        f"{cell(r.r2_at_a_s, '.0f')} | {r.coverage_pct:.0f} | {r.survivors_entered}/{r.n_survivors} | "
        f"{r.survivors_seen}/{r.n_survivors} | {r.hazards_met}/{r.n_hazards} | {r.min_clearance_cm:.1f} | {cell(r.min_robot_gap_cm, '.1f')} | {r.reason} |"
    )


def run_mazes(args: argparse.Namespace, project: Path) -> int:
    """Run the final-maze checks and print their table.

    Args:
        args: The parsed command line (mazes, maze_runs, modes, runs, ...).
        project: Temporary Webots project folder.

    Returns:
        Process exit code: 0 if every run passed, 1 otherwise.
    """
    jobs = []
    for world in args.mazes:
        for kind in args.maze_runs:
            for mode in args.modes:
                for seed in range(1, args.runs + 1):
                    jobs.append({"world": world, "kind": kind, "mode": mode, "seed": seed, "overrides": args.overrides,
                                 "tag": f"run_{world}_{kind}_{mode}{'_' + args.label if args.label else ''}_{seed}",
                                 "wall_seconds": args.wall_seconds, "sim_seconds": args.sim_seconds,
                                 "project": project, "port": FIRST_PORT + len(jobs)})
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        runs = list(pool.map(one_maze_run, jobs))
    print("| maze | run | mode | seed | result | robot 1 at B (s) | robot 1 back at A (s) | robot 2 at A (s) | "
          "coverage % | survivor dead ends entered | survivors seen | hazards met | min wall clearance (cm) | closest robots (cm) | reason |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for run in runs:
        print(format_maze_row(run))
    for run in runs:
        if run["errors"]:
            print(f"\nWEBOTS ERRORS in {run['tag']}:\n  " + "\n  ".join(run["errors"][:6]))
        if args.verbose and not run["result"].passed:
            print(f"\nstate changes of {run['tag']} (last 14):\n  " + "\n  ".join(run["events"][-14:]))
    return 0 if all(r["result"].passed for r in runs) else 1


def format_row(run: dict) -> str:
    """One markdown table row for a finished run."""
    r = run["result"]
    cell = lambda v, fmt: "-" if v is None else format(v, fmt)
    return (
        f"| {run['world']} | {run['mode']} {' '.join(run['overrides'])} | {run['seed']} | "
        f"{'PASS' if r.passed else 'INCOMPLETE' if run['incomplete'] else 'FAIL'} | "
        f"{cell(r.finish_s, '.0f')} | {r.touching_pct:.1f} | {r.out_of_range_pct:.0f} | "
        f"{cell(r.gap_mean_cm, '.1f')} / {cell(r.gap_std_cm, '.1f')} | {r.min_clearance_cm:.1f} | "
        f"{r.reason}{' (' + '; '.join(r.notes) + ')' if r.notes and not r.passed else ''} |"
    )


def main(argv: list[str]) -> int:
    """Command line entry point.

    Args:
        argv: See the module docstring.

    Returns:
        Process exit code: 0 if every run passed, 1 otherwise.
    """
    parser = argparse.ArgumentParser(description="Run the wall-following test controllers in the dev worlds.")
    parser.add_argument("--worlds", nargs="+", default=list(motion_runs.WORLD_SPECS), choices=list(motion_runs.WORLD_SPECS))
    parser.add_argument("--mazes", nargs="+", default=[], choices=FINAL_MAZES, help="run these final mazes instead of the dev worlds")
    parser.add_argument("--maze-runs", nargs="+", default=list(MAZE_RUNS), choices=MAZE_RUNS, help="which maze runs: robot 1 alone, both robots")
    parser.add_argument("--modes", nargs="+", default=None, choices=MODES, help="default: both for dev worlds, p for mazes")
    parser.add_argument("--runs", type=int, default=3, help="runs per world and mode (seeds 1..N)")
    parser.add_argument("--sim-seconds", type=float, default=299.0, help="simulated seconds every run must cover (the logger stops at 300)")
    parser.add_argument("--wall-seconds", type=float, default=90.0, help="safety limit in real seconds per run (a full run takes about 10-20 s)")
    parser.add_argument("--workers", type=int, default=3, help="Webots instances in parallel")
    parser.add_argument("--set", dest="overrides", nargs="*", default=[], metavar="NAME=VALUE", help="override config values")
    parser.add_argument("--sweep", default="", metavar="NAME=V1,V2,...", help="repeat every run once per value of one setting")
    parser.add_argument("--label", default="", help="added to the run names, to tell experiments apart")
    parser.add_argument("--verbose", action="store_true", help="print the controller's state changes of failed runs")
    args = parser.parse_args(argv)
    if args.modes is None:
        args.modes = ["p"] if args.mazes else list(MODES)

    RESULTS_DIR.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="motion_test_") as temp:
        project = Path(temp)
        (project / "worlds").mkdir()
        (project / "controllers").symlink_to(ROOT / "controllers")
        if args.mazes:
            return run_mazes(args, project)
        sweep = []  # one extra "NAME=VALUE" per variant; [""] means no sweep
        if args.sweep:
            name, values = args.sweep.split("=", 1)
            sweep = [f"{name}={value}" for value in values.split(",")]
        jobs = []
        for world in args.worlds:
            for mode in args.modes:
                for variant in sweep or [""]:
                    settings = [*args.overrides, *([variant] if variant else [])]
                    suffix = f"{args.label}{variant}".replace("=", "").replace(".", "p")
                    for seed in range(1, args.runs + 1):
                        tag = f"run_{world}_{mode}_{suffix + '_' if suffix else ''}{seed}"
                        jobs.append({"world": world, "mode": mode, "seed": seed, "overrides": settings, "tag": tag,
                                     "wall_seconds": args.wall_seconds, "sim_seconds": args.sim_seconds, "project": project, "port": FIRST_PORT + len(jobs)})
        with ThreadPoolExecutor(max_workers=args.workers) as pool:
            runs = list(pool.map(one_run, jobs))

    print("| world | mode | seed | result | finish (s) | touching % | out of IR range % | gap mean / std (cm) | min clearance (cm) | reason |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    for run in runs:
        print(format_row(run))
    print()
    for key in dict.fromkeys((r["world"], r["mode"], tuple(r["overrides"])) for r in runs):
        group = [r for r in runs if (r["world"], r["mode"], tuple(r["overrides"])) == key]
        passed = sum(r["result"].passed for r in group)
        incomplete = sum(r["incomplete"] for r in group)
        print(f"{key[0]} {key[1]} {' '.join(key[2])}: {passed}/{len(group)} passed"
              + (f", {incomplete} INCOMPLETE (hit the {args.wall_seconds:.0f} s safety limit)" if incomplete else ""))
    for run in runs:
        if run["errors"]:
            print(f"\nWEBOTS ERRORS in {run['tag']}:\n  " + "\n  ".join(run["errors"][:6]))
        if args.verbose and not run["result"].passed:
            print(f"\nstate changes of {run['tag']} (last 14):\n  " + "\n  ".join(run["events"][-14:]))
    return 0 if all(r["result"].passed for r in runs) else 1  # incomplete runs count as not passed


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
