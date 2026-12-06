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

These setups verify the design. The "exploratory" experiments below vary one
thing of T3 at a time; a failure there is a result, not a bug, so the runner
prints "FAIL (allowed)" and it does not change the exit code:
    V06..V16    cruise speed 0.06..0.16 m/s (T3 is 0.08)
    W095, W125  right-wall setpoint RIGHT_TARGET_IR 95 / 125 (T3 is 110)
    G05, G20    P gain x0.5 / x2 (T3 is x1)
    N1..N4      extra sensor noise, growing levels (NOISE_LEVELS; T3 is level 0)
    SV          survivors moved sideways in their dead ends, at random per seed
    SO          robots start shifted (up to 3 cm) and turned (up to 0.1 rad) per seed
SV and SO are done by the supervisor at t = 0 (supervisor_overrides).

Realistic repeats and the sweeps built on them (noise level 1 + SO start offsets):
    T1R..T8R    T1-T8 with noise level 1 and start offsets, so the seeds really
                differ (verification; not in the default --setups)
    K000..K800  P gain x0 .. x8 on T3R (T3R is x1)
    H000..H200  compass heading (damping) gain x0 .. x2 on T3R (incl. x0.1, x0.25)
    L25..L90    25 / 50 / 90 % of received radio messages dropped, on T3R
Settings equal to T3 (V08, W110, G10, N0) are not run again: T3 is the reference.
Setup names have no "-", because the run id is split on it.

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
sys.path.insert(0, str(ROOT / "controllers" / "scout"))

import gen_maze  # pyright: ignore[reportMissingImports]  # found via the sys.path lines above

import config as scout_config  # the scout's defaults, for the summary columns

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
T3_OVERRIDES = SETUPS["T3"]["overrides"]
# Extra sensor noise per level (names from controllers/scout/config.py). Each level
# roughly doubles the last. Encoder noise is per 32 ms step, in which a wheel turns
# about 0.12 rad at 0.08 m/s; the systematic errors (wheel scale, compass bias) are
# what odometry can't average out.
NOISE_LEVELS = {
    1: {
        "NOISE_ENC_STD_RAD": 0.002,
        "WHEEL_SCALE_ERROR": 0.005,
        "COMPASS_NOISE_STD_RAD": 0.01,
        "COMPASS_BIAS_RAD": 0.005,
        "IR_NOISE_REL": 0.02,
    },
    2: {
        "NOISE_ENC_STD_RAD": 0.005,
        "WHEEL_SCALE_ERROR": 0.01,
        "COMPASS_NOISE_STD_RAD": 0.02,
        "COMPASS_BIAS_RAD": 0.01,
        "IR_NOISE_REL": 0.05,
    },
    3: {
        "NOISE_ENC_STD_RAD": 0.01,
        "WHEEL_SCALE_ERROR": 0.02,
        "COMPASS_NOISE_STD_RAD": 0.05,
        "COMPASS_BIAS_RAD": 0.02,
        "IR_NOISE_REL": 0.1,
    },
    4: {
        "NOISE_ENC_STD_RAD": 0.02,
        "WHEEL_SCALE_ERROR": 0.04,
        "COMPASS_NOISE_STD_RAD": 0.1,
        "COMPASS_BIAS_RAD": 0.04,
        "IR_NOISE_REL": 0.2,
    },
}
for _speed in (0.06, 0.10, 0.12, 0.14, 0.16):
    SETUPS[f"V{round(_speed * 100):02d}"] = {
        "solo": False,
        "overrides": [*T3_OVERRIDES, f"CRUISE_SPEED_M_S={_speed}"],
        "exploratory": True,
    }
for _target in (95, 125):
    SETUPS[f"W{_target:03d}"] = {
        "solo": False,
        "overrides": [*T3_OVERRIDES, f"RIGHT_TARGET_IR={_target}.0"],
        "exploratory": True,
    }
for _name, _factor in (("G05", 0.5), ("G20", 2.0)):
    SETUPS[_name] = {
        "solo": False,
        "overrides": [*T3_OVERRIDES, f"P_GAIN_M_S_PER_IR={scout_config.P_GAIN_M_S_PER_IR * _factor:.5f}"],
        "exploratory": True,
    }
SETUPS["SV"] = {
    "solo": False,
    "overrides": T3_OVERRIDES,
    "exploratory": True,
    "supervisor_overrides": ["VARY_SURVIVORS=1"],
}
SETUPS["SO"] = {
    "solo": False,
    "overrides": T3_OVERRIDES,
    "exploratory": True,
    "start_offsets": True,
    "supervisor_overrides": ["START_OFFSET_MAX_M=0.03", "START_OFFSET_MAX_RAD=0.1"],
}
for _level, _noise in NOISE_LEVELS.items():
    SETUPS[f"N{_level}"] = {
        "solo": False,
        "overrides": [*T3_OVERRIDES, *(f"{k}={v}" for k, v in _noise.items())],
        "exploratory": True,
        "noise_level": _level,
    }
# Realistic repeats of T1-T8: noise level 1 plus the SO start offsets. Without them
# the seeds change almost nothing (T3 spread < 0.1 s), so "5 runs" would really be
# one run repeated; with them every seed is a genuinely different run.
NOISY_OVERRIDES = [f"{k}={v}" for k, v in NOISE_LEVELS[1].items()]
START_OFFSET_OVERRIDES = SETUPS["SO"]["supervisor_overrides"]
for _name in ("T1", "T2", "T3", "T4", "T6", "T7", "T8"):
    SETUPS[f"{_name}R"] = {
        **SETUPS[_name],
        "overrides": [*SETUPS[_name]["overrides"], *NOISY_OVERRIDES],
        "supervisor_overrides": START_OFFSET_OVERRIDES,
        "noise_level": 1,
        "realistic": True,
        "start_offsets": True,
    }
T3R_OVERRIDES = SETUPS["T3R"]["overrides"]


def _variant_of_t3r(extra: list[str]) -> dict:
    """Return an exploratory setup that is T3R plus the given scout overrides."""
    return {
        "solo": False,
        "overrides": [*T3R_OVERRIDES, *extra],
        "supervisor_overrides": START_OFFSET_OVERRIDES,
        "noise_level": 1,
        "exploratory": True,
        "start_offsets": True,
    }


# Gain sweeps on T3R, one gain at a time (the other stays at x1; x1 is T3R itself).
# K = P gain on the IR error, H = compass heading (damping) gain. The name gives the
# factor in hundredths: K025 = x0.25.
GAIN_FACTORS = {"K": (0.0, 0.25, 0.5, 2.0, 4.0, 8.0), "H": (0.0, 0.1, 0.25, 0.5, 2.0)}
GAIN_SETTINGS = {"K": "P_GAIN_M_S_PER_IR", "H": "HEADING_GAIN_M_S_PER_RAD"}
for _prefix, _factors in GAIN_FACTORS.items():
    for _factor in _factors:
        _name = GAIN_SETTINGS[_prefix]
        SETUPS[f"{_prefix}{round(_factor * 100):03d}"] = _variant_of_t3r(
            [f"{_name}={getattr(scout_config, _name) * _factor:.6f}"]
        )
# Radio message loss on T3R: each received message is dropped with this probability
# (L25 = 25 %). 0 % is T3R itself.
for _percent in (25, 50, 90):
    SETUPS[f"L{_percent}"] = _variant_of_t3r([f"RADIO_DROP_RATE={_percent / 100}"])
# Memory one parallel run needs: Webots plus the scout and supervisor controllers
# peaked at about 0.46 GB (maze_c, T3, 2026-12-06); 0.6 GB leaves a margin.
RUN_MEMORY_GB = 0.6
# Even headless, every Webots instance connects to an X display to draw its robot
# cameras. 15 instances on the desktop's display crashed its X server (Xwayland,
# 2026-12-06); 6 ran 159 runs safely (2026-12-05), so that is the cap there. With
# --xvfb the batch gets its own virtual display instead: safe for any number, results
# byte-identical, but the cameras are drawn by the CPU, so it is about 2.5 times
# slower (15 T3 runs at 6 workers: 86 s on the desktop, 218 s on Xvfb).
DESKTOP_MAX_WORKERS = 6
VIRTUAL_SCREEN = "1280x720x24"  # small: no 3D view is drawn, only the robot cameras


def default_workers(own_display: bool) -> int:
    """Return how many Webots runs to start in parallel on this machine.

    One per CPU core minus one (left for the system and this script), but no more
    than the available memory holds at RUN_MEMORY_GB per run, and no more than
    DESKTOP_MAX_WORKERS when the runs share the desktop's display. Results don't
    depend on it: Webots steps the simulation, not the wall clock.

    Args:
        own_display: True if the batch runs on its own virtual display (Xvfb).

    Returns:
        The number of workers, at least 1.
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

    Returns:
        The Xvfb process (stop it when the batch is done), or None if Xvfb is not
        installed or did not start; then the runs use the desktop's display.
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


# The supervisor stops logging at 300 s (SPEC §1); 299 s is the last full sample.
SIM_SECONDS = 299.0
POLL_INTERVAL_S = 1.0  # how often the logs are checked while Webots runs
SUPERVISOR_LINE = 'controller "supervisor_logger"'
WEBOTS_FLAGS = ("--batch", "--mode=fast", "--no-rendering", "--minimize", "--stdout", "--stderr")
FIRST_PORT = 2000  # each parallel Webots needs its own port
ROBOT_LINE = 'controller "scout"\n'
# Columns of the scout step log (logger.LOG_COLUMNS), counted from 0.
TIME_COLUMN, STATE_COLUMN, SURVIVORS_COLUMN = 4, 6, 10


def run_id_for(layout: str, setup: str, seed: int) -> str:
    """Build the shared run id, e.g. "maze_b-T2-03" (SPEC §8)."""
    return f"{layout}-{setup}-{seed:02d}"


def start_delay_s(setup: str, seed: int) -> float:
    """Return robot 2's start delay in seconds for a setup and seed (0 if it starts at once)."""
    return SETUPS[setup].get("delay_per_seed_s", 0.0) * seed


def setting(setup: str, name: str) -> float:
    """Return a scout setting's value in a setup: its override, else the config.py default.

    Args:
        setup: Setup id, a key of SETUPS.
        name: Name of a numeric setting in controllers/scout/config.py.

    Returns:
        The value used in that setup's runs.
    """
    for item in SETUPS[setup]["overrides"]:
        key, value = item.split("=", 1)
        if key == name:
            return float(value)
    return float(getattr(scout_config, name))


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
    # Nobody watches
    # a headless run, so its demo visuals are switched off unless asked for.
    # The seed picks the supervisor's scenario variation (SV, SO); unused otherwise.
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
            # The runner stops Webots once the simulation reaches SIM_SECONDS, sometimes
            # just before the scout logs DONE at the limit; that is the same failure.
            last_t = float(rows[-1][TIME_COLUMN]) if rows and len(rows[-1]) > TIME_COLUMN else 0.0
            if last_t >= SIM_SECONDS - 1.0:
                return f"FAIL robot {robot} hit the time limit"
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

    Args:
        argv: Command line arguments (without the program name).

    Returns:
        Process exit code: 0 if every run passed or failed as allowed, else 1.
    """
    parser = argparse.ArgumentParser(description="Run the scout experiments headless in Webots.")
    parser.add_argument("--layouts", nargs="+", default=list(LAYOUTS), choices=LAYOUTS)
    parser.add_argument(
        "--setups",
        nargs="+",
        default=[s for s in SETUPS if kind(s) == "verification" and not SETUPS[s].get("realistic")],
        choices=list(SETUPS),
        help="default: the verification setups T1-T8",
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
    """Run every (layout, setup, seed) job of the command line and print one line per run.

    Args:
        args: The parsed command line of main().
        workers: Number of Webots instances in parallel.

    Returns:
        Process exit code: 0 if every run passed or failed as allowed, else 1.
    """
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
