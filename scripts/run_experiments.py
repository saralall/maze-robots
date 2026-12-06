"""Run the scout experiments headless in Webots and collect their logs.

For each run it writes a temporary copy of the maze world with the run's settings as
controller arguments, runs Webots in fast mode until the scouts are DONE or the time
limit is logged, and prints PASS/FAIL. The files in worlds/ are never touched.

Setups (R = realistic: noise level 1 on the sensors and random start offsets):
    T1R  robot 1 alone, no radio            T2R  two robots, no radio
    T3R  two robots with radio              T4R  as T3R with bang-bang instead of PD
    T8R  as T3R, robot 2 breaks down at 40 s (only robot 1 must finish)
    SV   two robots with radio, no extra noise, survivors moved away from the wall
         (an experiment: a failure is a result, "FAIL (allowed)")
Odometry vs true position needs no runs of its own: every run logs both.

Run id: <layout>-<setup>-<seed:02d>, e.g. maze_b-T2R-03 (setup names have no "-").
Usage:
    uv run python scripts/run_experiments.py --layouts maze_a --setups T3R --seeds 1
"""

import argparse
import csv
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))

import gen_maze  # found via the sys.path line above

RESULTS_DIR = ROOT / "results"
LAYOUTS = ("maze_a", "maze_b", "maze_c")
# solo: robot 2 is taken out of the world; overrides: NAME=VALUE settings for the scouts.
RADIO_P = ["RADIO_ENABLED=1", "MODE=p"]
# Noise level 1: encoder noise is per 32 ms step, in which a wheel turns about 0.12 rad
# at 0.08 m/s. Without noise and start offsets the seeds change almost nothing (spread
# < 0.1 s), so five runs would be one run repeated.
NOISE = [
    "NOISE_ENC_STD_RAD=0.002",
    "WHEEL_SCALE_ERROR=0.005",
    "COMPASS_NOISE_STD_RAD=0.01",
    "COMPASS_BIAS_RAD=0.005",
    "IR_NOISE_REL=0.02",
]
START_OFFSETS = ["START_OFFSET_MAX_M=0.03", "START_OFFSET_MAX_RAD=0.1"]
SETUPS = {
    "T1R": {"solo": True, "overrides": ["RADIO_ENABLED=0", "MODE=p", *NOISE]},
    "T2R": {"solo": False, "overrides": ["RADIO_ENABLED=0", "MODE=p", *NOISE]},
    "T3R": {"solo": False, "overrides": [*RADIO_P, *NOISE]},
    "T4R": {"solo": False, "overrides": ["RADIO_ENABLED=1", "MODE=bang_bang", *NOISE]},
    "T8R": {"solo": False, "overrides": [*RADIO_P, *NOISE], "robot_2_fail_at_s": 40.0},
    "SV": {
        "solo": False,
        "overrides": RADIO_P,
        "exploratory": True,
        "supervisor_overrides": ["VARY_SURVIVORS=1"],
    },
}
for _name in ("T1R", "T2R", "T3R", "T4R", "T8R"):
    SETUPS[_name].update(supervisor_overrides=START_OFFSETS, noise_level=1, start_offsets=True)
RUN_MEMORY_GB = 0.6  # one run peaked at about 0.46 GB
# Even headless, every Webots connects to an X display to draw the robot cameras: 15 on
# the desktop's display crashed it, 6 were safe. --xvfb gives the batch its own display
# (any number, same results, about 2.5 times slower: the CPU draws the cameras).
DESKTOP_MAX_WORKERS = 6
VIRTUAL_SCREEN = "1280x720x24"  # small: no 3D view is drawn, only the robot cameras


def default_workers(own_display: bool) -> int:
    """Return how many Webots runs to start in parallel on this machine.

    One per CPU core minus one (left for the system and this script), but no more
    than the available memory holds at RUN_MEMORY_GB per run, and no more than
    DESKTOP_MAX_WORKERS when the runs share the desktop's display. Results don't
    depend on it: Webots steps the simulation, not the wall clock.
    """
    workers = (os.cpu_count() or 2) - 1
    try:
        meminfo = Path("/proc/meminfo").read_text(encoding="utf-8")
        available_kb = next(int(line.split()[1]) for line in meminfo.splitlines() if line.startswith("MemAvailable:"))
        workers = min(workers, int(available_kb / 1024**2 / RUN_MEMORY_GB))
    except (OSError, StopIteration, ValueError):
        pass  # not Linux: the core count alone
    if not own_display:
        workers = min(workers, DESKTOP_MAX_WORKERS)
    return max(1, workers)


def start_virtual_display() -> subprocess.Popen | None:
    """Start an Xvfb display for this batch and point DISPLAY at it.

    The Webots processes started afterwards inherit the environment, so they draw
    their robot cameras there and never touch the desktop's display.
    """
    xvfb = shutil.which("Xvfb")
    if xvfb is None:
        return None
    read_fd, write_fd = os.pipe()
    # -displayfd: Xvfb picks a free display number and writes it to the pipe.
    process = subprocess.Popen(
        [xvfb, "-displayfd", str(write_fd), "-screen", "0", VIRTUAL_SCREEN, "-nolisten", "tcp"],
        pass_fds=(write_fd,),
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    os.close(write_fd)
    with os.fdopen(read_fd) as pipe:
        number = pipe.readline().strip()
    if not number:
        process.kill()
        return None
    os.environ["DISPLAY"] = f":{number}"
    os.environ["QT_QPA_PLATFORM"] = "xcb"  # Webots' Qt must use X, not the desktop's Wayland
    # One CPU render thread per Webots: many parallel instances otherwise start far more
    # threads than there are cores (15 runs: 149 s instead of 228 s).
    os.environ["LP_NUM_THREADS"] = "1"
    return process


# The supervisor stops logging at 300 s; 299 s is the last full sample.
SIM_SECONDS = 299.0
POLL_INTERVAL_S = 1.0  # how often the logs are checked while Webots runs
SUPERVISOR_LINE = 'controller "supervisor_logger"'
WEBOTS_FLAGS = ("--batch", "--mode=fast", "--no-rendering", "--minimize", "--stdout", "--stderr")
FIRST_PORT = 2000  # each parallel Webots needs its own port
ROBOT_LINE = 'controller "scout"\n'


def run_id_for(layout: str, setup: str, seed: int) -> str:
    """Build the shared run id, e.g. "maze_b-T2R-03"."""
    return f"{layout}-{setup}-{seed:02d}"


def kind(setup: str) -> str:
    """Return "experiment" for the exploratory setups and "verification" for the others."""
    return "experiment" if SETUPS[setup].get("exploratory") else "verification"


def robot2_fail_s(setup: str) -> float:
    """Return the time in seconds at which robot 2 breaks down in a setup (0 if it never does)."""
    return SETUPS[setup].get("robot_2_fail_at_s", 0.0)


def finishers(setup: str) -> list[int]:
    """Return the robots that must reach DONE in a setup: robot 2 can't after a breakdown."""
    if SETUPS[setup]["solo"] or robot2_fail_s(setup) > 0:
        return [1]
    return [1, 2]


def build_world(layout: str, setup: str, seed: int, project: Path, visuals: bool = False) -> Path:
    """Write the temporary world of one run."""
    run_id = run_id_for(layout, setup, seed)
    spec = SETUPS[setup]
    overrides = [f"RUN_ID={run_id}", f"SEED={seed}", *spec["overrides"]]
    if robot2_fail_s(setup) > 0:
        overrides.append(f"ROBOT_2_FAIL_AT_S={robot2_fail_s(setup)}")
    text = (ROOT / "worlds" / f"{layout}.wbt").read_text(encoding="utf-8")
    if spec["solo"]:
        head, found, tail = text.partition("DEF ROBOT_2 E-puck {")
        if not found:
            raise ValueError(f"{layout} has no robot 2")
        text = head + tail.split("\n}\n", 1)[1]  # the robot node ends with a "}" line

    if ROBOT_LINE not in text:
        raise ValueError(f"{layout} has no scout robot")
    args = "".join(f'    "{a}"\n' for a in overrides)
    text = text.replace(ROBOT_LINE, f"{ROBOT_LINE}  controllerArgs [\n{args}  ]\n")
    text = text.replace("WorldInfo {\n  basicTimeStep", f"WorldInfo {{\n  randomSeed {seed}\n  basicTimeStep", 1)
    path = project / "worlds" / f"{run_id}.wbt"
    if SUPERVISOR_LINE not in text:
        raise ValueError(f"{layout} has no supervisor_logger")
    # Nobody watches a headless run, so its demo visuals are switched off unless asked for.
    # The seed picks the supervisor's scenario variation (start offsets, survivors off the wall).
    supervisor_args = [
        f"RUN_ID={run_id}",
        f"VISUALS={int(visuals)}",
        f"SEED={seed}",
        *spec.get("supervisor_overrides", []),
    ]
    args = "\n    ".join(f'"{a}"' for a in supervisor_args)
    text = text.replace(SUPERVISOR_LINE, f"{SUPERVISOR_LINE}\n  controllerArgs [\n    {args}\n  ]", 1)
    path.write_text(text, encoding="utf-8")
    return path


def last_logged_time(log: Path) -> float:
    """Simulated time of the last row of a supervisor log (0.0 if it has none yet)."""
    row = last_row(log)
    try:
        return float(row[1])
    except (IndexError, ValueError):
        return 0.0


def last_row(log: Path) -> list[str]:
    """Return the cells of the last row of a log, or [] if there is none yet."""
    try:
        with log.open("rb") as file:
            file.seek(0, os.SEEK_END)
            file.seek(max(file.tell() - 400, 0))
            last = file.read().decode("utf-8", errors="ignore").splitlines()[-1]
        return last.split(",")
    except (OSError, IndexError):
        return []


def last_state(scout_log: Path) -> str:
    """Return the state in the last row of a scout log, or "" if there is none yet."""
    rows = read_rows(scout_log)
    return (rows[-1].get("state") or "") if rows else ""


def read_rows(scout_log: Path) -> list[dict[str, str]]:
    """Return the data rows of a scout log by column name, or [] if it is missing."""
    try:
        with scout_log.open(newline="", encoding="utf-8") as file:
            return list(csv.DictReader(file))
    except OSError:
        return []


def verdict(robot_rows: list[list[dict[str, str]]], n_survivors: int) -> str:
    """Judge one run from the scout logs.

    A run passes when every robot is DONE before the time limit (DONE at the limit
    means the mission timed out) and knows every survivor of the maze. The time is
    that of the first DONE row, as in analysis/experiments.py: the scout keeps
    logging after DONE until the runner stops Webots.
    """
    for robot, rows in enumerate(robot_rows, start=1):
        row = next((r for r in rows if r["state"] == "DONE" and r["survivors_found"]), None)
        if row is None:
            # The runner stops Webots once the simulation reaches SIM_SECONDS, sometimes
            # just before the scout logs DONE at the limit; that is the same failure.
            last_t = float(rows[-1]["t"] or 0.0) if rows else 0.0
            if last_t >= SIM_SECONDS - 1.0:
                return f"FAIL robot {robot} hit the time limit"
            return f"FAIL robot {robot} not DONE"
        if float(row["t"]) >= SIM_SECONDS:
            return f"FAIL robot {robot} hit the time limit"
        if int(row["survivors_found"]) < n_survivors:
            return f"FAIL robot {robot} knows {row['survivors_found']}/{n_survivors} survivors"
    return "PASS"


def one_run(job: dict) -> dict:
    """Run one simulation until both scouts are DONE or the time limit is logged."""
    run_id = run_id_for(job["layout"], job["setup"], job["seed"])
    robots = [1] if SETUPS[job["setup"]]["solo"] else [1, 2]
    true_log = RESULTS_DIR / f"true_{run_id}.csv"
    scout_logs = [RESULTS_DIR / f"scout_{run_id}_r{r}.csv" for r in robots]
    finisher_logs = [RESULTS_DIR / f"scout_{run_id}_r{r}.csv" for r in finishers(job["setup"])]
    for old in [true_log, *scout_logs, *(RESULTS_DIR / f"reports_{run_id}_r{r}.csv" for r in robots)]:
        old.unlink(missing_ok=True)  # one set of logs per run id, so nothing is mixed
    world_path = build_world(job["layout"], job["setup"], job["seed"], job["project"], job["visuals"])

    webots = shutil.which("webots")
    if webots is None:
        raise SystemExit("webots is not on the PATH (see README, section 1)")
    started = time.monotonic()
    process = subprocess.Popen(
        [webots, *WEBOTS_FLAGS, f"--port={job['port']}", str(world_path)],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    while process.poll() is None:
        all_done = all(last_state(log) == "DONE" for log in finisher_logs)
        timed_out = time.monotonic() - started > job["wall_seconds"]
        if all_done or last_logged_time(true_log) >= SIM_SECONDS or timed_out:
            if all_done:
                time.sleep(POLL_INTERVAL_S)  # let the supervisor log a little past the finish
            os.killpg(process.pid, signal.SIGKILL)  # kills the launcher and the real Webots process
            break
        time.sleep(POLL_INTERVAL_S)
    output, _ = process.communicate()
    lines = [ln for ln in output.splitlines() if "Fontconfig" not in ln]
    layout = gen_maze.parse_layout((ROOT / "worlds" / "layouts" / f"{job['layout']}.txt").read_text(encoding="utf-8"))
    n_survivors = len(gen_maze.cells_with(layout, gen_maze.SURVIVOR_CHAR))
    result = verdict([read_rows(log) for log in finisher_logs], n_survivors)
    return {**job, "run_id": run_id, "wall_s": time.monotonic() - started, "verdict": result, "lines": lines}


def main(argv: list[str]) -> int:
    """Run the chosen experiments and print one PASS/FAIL line per run.

    The summary CSV and charts are made afterwards by analysis/experiments.py and
    analysis/plots.py.
    """
    parser = argparse.ArgumentParser(description="Run the scout experiments headless in Webots.")
    parser.add_argument("--layouts", nargs="+", default=list(LAYOUTS), choices=LAYOUTS)
    parser.add_argument(
        "--setups",
        nargs="+",
        default=[s for s in SETUPS if kind(s) == "verification"],
        choices=list(SETUPS),
        help="default: every setup except SV",
    )
    parser.add_argument("--seeds", type=int, default=5, help="runs per setup and layout (seeds 1..N)")
    parser.add_argument("--first-seed", type=int, default=1, help="first seed (to add runs later)")
    parser.add_argument(
        "--workers",
        type=int,
        default=0,
        help="Webots instances in parallel (default: CPU cores - 1, limited by free memory; "
        f"at most {DESKTOP_MAX_WORKERS} on the desktop's display)",
    )
    parser.add_argument(
        "--xvfb",
        action="store_true",
        help="run on a private Xvfb display: never touches the desktop, any number of "
        "workers, but about 2.5 times slower",
    )
    parser.add_argument("--wall-seconds", type=float, default=240.0, help="safety limit in real seconds per run")
    parser.add_argument("--verbose", action="store_true", help="print every run's controller output")
    parser.add_argument("--visuals", action="store_true", help="keep the supervisor's demo visuals on")
    args = parser.parse_args(argv)

    RESULTS_DIR.mkdir(exist_ok=True)
    display = start_virtual_display() if args.xvfb else None
    if args.xvfb and display is None:
        print("Xvfb is not installed or did not start; using the desktop's display", flush=True)
    workers = args.workers or default_workers(own_display=display is not None)
    print(f"{workers} workers, display {'Xvfb ' + os.environ['DISPLAY'] if display else 'of the desktop'}", flush=True)
    try:
        return run_jobs(args, workers)
    finally:
        if display is not None:
            display.terminate()


def run_jobs(args: argparse.Namespace, workers: int) -> int:
    """Run every (layout, setup, seed) job of the command line and print one line per run."""
    with tempfile.TemporaryDirectory(prefix="scout_runs_") as temp:
        project = Path(temp)
        (project / "worlds").mkdir()
        (project / "controllers").symlink_to(ROOT / "controllers")
        jobs = [
            {
                "layout": layout,
                "setup": setup,
                "seed": seed,
                "project": project,
                "wall_seconds": args.wall_seconds,
                "visuals": args.visuals,
            }
            for layout in args.layouts
            for setup in args.setups
            for seed in range(args.first_seed, args.first_seed + args.seeds)
        ]
        for i, job in enumerate(jobs):
            job["port"] = FIRST_PORT + i  # each parallel Webots needs its own port
        failed = 0
        with ThreadPoolExecutor(max_workers=workers) as pool:
            for run in pool.map(one_run, jobs):
                errors = [ln for ln in run["lines"] if "Traceback" in ln or "Error" in ln]
                result = run["verdict"]
                if result != "PASS" and kind(run["setup"]) == "experiment" and not errors:
                    result = result.replace("FAIL", "FAIL (allowed):", 1)  # a result, not a bug
                else:
                    failed += result != "PASS" or bool(errors)
                note = "  ERRORS" if errors else ""
                print(f"{run['run_id']}: {result}, {run['wall_s']:.0f} s real{note}", flush=True)
                for line in run["lines"] if args.verbose or errors else []:
                    print("   ", line)
    print(f"{len(jobs) - failed}/{len(jobs)} runs passed (allowed failures of experiments count as passed)")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
