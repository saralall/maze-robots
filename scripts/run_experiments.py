"""Run the scout experiments (SPEC §11) headless in Webots and collect their logs.

Purpose: the experiments need many identical runs: every setup on every final maze
with several seeds. For each run this script writes a temporary copy of the maze
world in which both robots run the "scout" controller with the run's settings and
the supervisor gets the shared run id. Then it runs Webots in fast mode until both
scouts are DONE or the supervisor's log reaches the time limit. The files in
worlds/ are never touched.

Setups (SPEC §11):
    T1  one robot (robot 2 is taken out of the world), no radio: the baseline.
    T2  two robots, no radio: each drives the full round trip.
    T3  two robots with radio: the "half done" stop rule and shared survivors.
    T4  as T3 but with bang-bang wall following instead of P (compare with T3).
    T6  robot 1 alone with radio on: the partner has failed. Robot 1 waits at B
        until the timeout, then drives back (what does cooperation cost then?).
    T7  as T3, but robot 2 starts late: 6 s x seed (6, 12, ..., 30 s), so the
        five seeds give five different start delays.
    T8  as T3, but robot 2 breaks down at 40 s: it stops and goes silent. Robot 1
        waits at B until the timeout and then drives robot 2's half too. Only
        robot 1 has to finish.
T5 (odometry vs true position) needs no runs of its own: every run logs both.

Run id: <layout>-<setup>-<seed as two digits>, e.g. maze_b-T2-03 (SPEC §8). Each run
writes results/true_<run_id>.csv (supervisor), results/scout_<run_id>_r<id>.csv and
results/survivors_<run_id>_r<id>.csv (scouts). After the runs, the analysis
(analysis/experiments.py) turns them into results/summary.csv.

Devices used: none. It starts Webots as a separate program (it must be on the PATH).

Usage:
    uv run python scripts/run_experiments.py --layouts maze_a --setups T3 --seeds 1
    uv run python scripts/run_experiments.py                     # everything: 3 x 7 x 5 runs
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

import run_motion_tests  # pyright: ignore[reportMissingImports]  # found via the sys.path line above

RESULTS_DIR = ROOT / "results"
LAYOUTS = ("maze_a", "maze_b", "maze_c")
# Per setup: robot 1 alone or both robots, and the config overrides for the scouts.
SETUPS = {
    "T1": {"solo": True, "overrides": ["RADIO_ENABLED=0", "MODE=p"]},
    "T2": {"solo": False, "overrides": ["RADIO_ENABLED=0", "MODE=p"]},
    "T3": {"solo": False, "overrides": ["RADIO_ENABLED=1", "MODE=p"]},
    "T4": {"solo": False, "overrides": ["RADIO_ENABLED=1", "MODE=bang_bang"]},
    "T6": {"solo": True, "overrides": ["RADIO_ENABLED=1", "MODE=p"]},
    "T7": {"solo": False, "overrides": ["RADIO_ENABLED=1", "MODE=p"], "delay_per_seed_s": 6.0},
    "T8": {"solo": False, "overrides": ["RADIO_ENABLED=1", "MODE=p"], "robot_2_fail_at_s": 40.0},
}
# The supervisor stops logging at 300 s (SPEC §1); 299 s is the last full sample.
SIM_SECONDS = 299.0
POLL_INTERVAL_S = 1.0  # how often the logs are checked while Webots runs
SUPERVISOR_LINE = 'controller "supervisor_logger"'
# Columns of the scout step log (SPEC §8): 5 = t, 7 = state, 13 = survivors_found.
TIME_COLUMN, STATE_COLUMN, SURVIVORS_COLUMN = 4, 6, 12


def run_id_for(layout: str, setup: str, seed: int) -> str:
    """Build the shared run id, e.g. "maze_b-T2-03" (SPEC §8)."""
    return f"{layout}-{setup}-{seed:02d}"


def start_delay_s(setup: str, seed: int) -> float:
    """Return robot 2's start delay in seconds for a setup and seed (0 if it starts at once)."""
    return SETUPS[setup].get("delay_per_seed_s", 0.0) * seed


def robot2_fail_s(setup: str) -> float:
    """Return the time in seconds at which robot 2 breaks down in a setup (0 if it never does)."""
    return SETUPS[setup].get("robot_2_fail_at_s", 0.0)


def finishers(setup: str) -> list[int]:
    """Return the robots that must reach DONE in a setup: robot 2 can't after a breakdown."""
    if SETUPS[setup]["solo"] or robot2_fail_s(setup) > 0:
        return [1]
    return [1, 2]


def build_world(layout: str, setup: str, seed: int, project: Path, visuals: bool = False) -> Path:
    """Write the temporary world of one run.

    Args:
        layout: Maze name, e.g. "maze_a".
        setup: Setup id, a key of SETUPS.
        seed: Random seed of the simulation (changes the sensor noise).
        project: Temporary Webots project folder (its controllers/ links to the real one).
        visuals: Keep the supervisor's demo visuals on (only to check that they
            change nothing for the robots).

    Returns:
        Path of the world file; its name is the run id, so its logs are unique.
    """
    run_id = run_id_for(layout, setup, seed)
    spec = SETUPS[setup]
    overrides = [f"RUN_ID={run_id}", f"SETUP={setup}", f"SEED={seed}", f"LAYOUT={layout}", *spec["overrides"]]
    if "delay_per_seed_s" in spec:
        overrides.append(f"ROBOT_2_START_DELAY_S={start_delay_s(setup, seed)}")
    if robot2_fail_s(setup) > 0:
        overrides.append(f"ROBOT_2_FAIL_AT_S={robot2_fail_s(setup)}")
    # The motion test runner already knows how to set the robots' controller and
    # arguments, the seed, and how to take robot 2 out.
    path = run_motion_tests.build_world(layout, "scout", overrides, seed, run_id, project, spec["solo"])
    text = path.read_text(encoding="utf-8")
    if SUPERVISOR_LINE not in text:
        raise ValueError(f"{layout} has no supervisor_logger")
    # The supervisor takes the run id from its first controller argument. Nobody watches
    # a headless run, so its demo visuals are switched off unless asked for.
    args = f'"{run_id}"\n    "VISUALS={int(visuals)}"'
    text = text.replace(SUPERVISOR_LINE, f"{SUPERVISOR_LINE}\n  controllerArgs [\n    {args}\n  ]", 1)
    path.write_text(text, encoding="utf-8")
    return path


def last_row(scout_log: Path) -> list[str]:
    """Return the cells of the last row of a scout log, or [] if there is none yet."""
    try:
        with scout_log.open("rb") as file:
            file.seek(0, os.SEEK_END)
            file.seek(max(file.tell() - 400, 0))
            last = file.read().decode("utf-8", errors="ignore").splitlines()[-1]
        return last.split(",")
    except (OSError, IndexError):
        return []


def last_state(scout_log: Path) -> str:
    """Return the state in the last row of a scout log, or "" if there is none yet."""
    row = last_row(scout_log)
    return row[STATE_COLUMN] if len(row) > STATE_COLUMN else ""


def read_rows(scout_log: Path) -> list[list[str]]:
    """Return the data rows of a scout log (cells as text), or [] if it is missing."""
    try:
        with scout_log.open(newline="", encoding="utf-8") as file:
            return list(csv.reader(file))[1:]  # skip the header row
    except OSError:
        return []


def verdict(robot_rows: list[list[list[str]]], n_survivors: int) -> str:
    """Judge one run from the scout logs.

    A run passes when every robot is DONE before the time limit (DONE at the limit
    means the mission timed out) and knows every survivor of the maze. The time is
    that of the first DONE row, as in analysis/experiments.py: the scout keeps
    logging after DONE until the runner stops Webots.

    Args:
        robot_rows: The data rows of each robot's scout log (cells as text).
        n_survivors: Number of survivors in the maze.

    Returns:
        "PASS", or "FAIL" with the reason.
    """
    for robot, rows in enumerate(robot_rows, start=1):
        row = next((r for r in rows if len(r) > SURVIVORS_COLUMN and r[STATE_COLUMN] == "DONE"), None)
        if row is None:
            return f"FAIL robot {robot} not DONE"
        if float(row[TIME_COLUMN]) >= SIM_SECONDS:
            return f"FAIL robot {robot} hit the time limit"
        if int(row[SURVIVORS_COLUMN]) < n_survivors:
            return f"FAIL robot {robot} knows {row[SURVIVORS_COLUMN]}/{n_survivors} survivors"
    return "PASS"


def one_run(job: dict) -> dict:
    """Run one simulation until both scouts are DONE or the time limit is logged.

    Args:
        job: layout, setup, seed, project, port, wall_seconds and visuals.

    Returns:
        The job plus "run_id", "wall_s" (real seconds), "verdict" (see verdict())
        and "lines" (the controllers' output).
    """
    run_id = run_id_for(job["layout"], job["setup"], job["seed"])
    robots = [1] if SETUPS[job["setup"]]["solo"] else [1, 2]
    true_log = RESULTS_DIR / f"true_{run_id}.csv"
    scout_logs = [RESULTS_DIR / f"scout_{run_id}_r{r}.csv" for r in robots]
    finisher_logs = [RESULTS_DIR / f"scout_{run_id}_r{r}.csv" for r in finishers(job["setup"])]
    for old in [true_log, *scout_logs, *(RESULTS_DIR / f"survivors_{run_id}_r{r}.csv" for r in robots)]:
        old.unlink(missing_ok=True)  # one set of logs per run id, so nothing is mixed
    world_path = build_world(job["layout"], job["setup"], job["seed"], job["project"], job["visuals"])

    webots = shutil.which("webots")
    if webots is None:
        raise SystemExit("webots is not on the PATH (see README, section 1)")
    started = time.monotonic()
    process = subprocess.Popen(
        [webots, *run_motion_tests.WEBOTS_FLAGS, f"--port={job['port']}", str(world_path)],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True,
    )
    while process.poll() is None:
        all_done = all(last_state(log) == "DONE" for log in finisher_logs)
        timed_out = time.monotonic() - started > job["wall_seconds"]
        if all_done or run_motion_tests.last_logged_time(true_log) >= SIM_SECONDS or timed_out:
            if all_done:
                time.sleep(POLL_INTERVAL_S)  # let the supervisor log a little past the finish
            os.killpg(process.pid, signal.SIGKILL)  # kills the launcher and the real Webots process
            break
        time.sleep(POLL_INTERVAL_S)
    output, _ = process.communicate()
    lines = [ln for ln in output.splitlines() if "Fontconfig" not in ln]
    gen_maze = run_motion_tests.motion_runs.gen_maze
    n_survivors = len(gen_maze.cells_with(run_motion_tests.motion_runs.load_maze_layout(job["layout"]), gen_maze.SURVIVOR_CHAR))
    result = verdict([read_rows(log) for log in finisher_logs], n_survivors)
    return {**job, "run_id": run_id, "wall_s": time.monotonic() - started, "verdict": result, "lines": lines}


def main(argv: list[str]) -> int:
    """Run the chosen experiments and print one PASS/FAIL line per run.

    The summary CSV and charts are made afterwards by analysis/experiments.py and
    analysis/plots.py.

    Args:
        argv: Command line arguments (without the program name).

    Returns:
        Process exit code: 0 if every run passed, else 1.
    """
    parser = argparse.ArgumentParser(description="Run the scout experiments headless in Webots.")
    parser.add_argument("--layouts", nargs="+", default=list(LAYOUTS), choices=LAYOUTS)
    parser.add_argument("--setups", nargs="+", default=list(SETUPS), choices=list(SETUPS))
    parser.add_argument("--seeds", type=int, default=5, help="runs per setup and layout (seeds 1..N)")
    parser.add_argument("--first-seed", type=int, default=1, help="first seed (to add runs later)")
    parser.add_argument("--workers", type=int, default=3, help="Webots instances in parallel")
    parser.add_argument("--wall-seconds", type=float, default=240.0, help="safety limit in real seconds per run")
    parser.add_argument("--verbose", action="store_true", help="print every run's controller output")
    parser.add_argument("--visuals", action="store_true", help="keep the supervisor's demo visuals on")
    args = parser.parse_args(argv)

    RESULTS_DIR.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="scout_runs_") as temp:
        project = Path(temp)
        (project / "worlds").mkdir()
        (project / "controllers").symlink_to(ROOT / "controllers")
        jobs = [
            {"layout": layout, "setup": setup, "seed": seed, "project": project, "wall_seconds": args.wall_seconds,
             "visuals": args.visuals}
            for layout in args.layouts
            for setup in args.setups
            for seed in range(args.first_seed, args.first_seed + args.seeds)
        ]
        for i, job in enumerate(jobs):
            job["port"] = run_motion_tests.FIRST_PORT + i  # each parallel Webots needs its own port
        failed = 0
        with ThreadPoolExecutor(max_workers=args.workers) as pool:
            for run in pool.map(one_run, jobs):
                errors = [ln for ln in run["lines"] if "Traceback" in ln or "Error" in ln]
                failed += run["verdict"] != "PASS" or bool(errors)
                note = "  ERRORS" if errors else ""
                print(f"{run['run_id']}: {run['verdict']}, {run['wall_s']:.0f} s real{note}", flush=True)
                for line in run["lines"] if args.verbose or errors else []:
                    print("   ", line)
    print(f"{len(jobs) - failed}/{len(jobs)} runs passed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
