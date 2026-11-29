"""Smoke-test every project package, each in a separate process.

A package that crashes (e.g. "illegal instruction" on an old CPU) only fails
its own check, so one bad package cannot hide the results of the others.
Run with:  uv run --all-groups python scripts/check_env.py
"""

import shutil
import subprocess
import sys

PY = sys.executable

# name -> command. Each one does real work, not just an import, so that
# CPU-specific compiled code actually runs.
CHECKS = {
    # --- regular ---
    "numpy": [
        PY,
        "-c",
        (
            "import numpy as np; a = np.random.rand(300, 300); (a @ a).sum(); "
            "np.sort(a); np.linalg.inv(a + 300 * np.eye(300)); print(np.__version__)"
        ),
    ],
    # --- analysis ---
    "pandas + tabulate": [
        PY,
        "-c",
        (
            "import pandas as pd; df = pd.DataFrame({'s': ['a', 'b', 'a'], 't': [1.0, 2.0, 3.0]}); "
            "print(df.groupby('s').t.mean().to_markdown()); print(pd.__version__)"
        ),
    ],
    "matplotlib": [
        PY,
        "-c",
        (
            "import io, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt; "
            "plt.plot([0, 1], [1, 0]); plt.savefig(io.BytesIO(), format='png'); "
            "print(matplotlib.__version__)"
        ),
    ],
    "seaborn": [
        PY,
        "-c",
        (
            "import io, matplotlib; import seaborn as sns; matplotlib.use('Agg'); import matplotlib.pyplot as plt; "
            "sns.boxplot([0, 1]); plt.savefig(io.BytesIO(), format='png'); "
            "print(sns.__version__)"
        ),
    ],
    "ipykernel": [PY, "-c", "import ipykernel; print(ipykernel.__version__)"],
    "jupyterlab": ["jupyter", "lab", "--version"],
    "jupytext": ["jupytext", "--version"],
    # --- dev ---
    "pytest": [PY, "-m", "pytest", "--version"],
    "ruff": ["ruff", "--version"],
    "basedpyright": ["basedpyright", "--version"],
}

# Exit codes that mean "illegal instruction": POSIX signal, shell style, Windows.
ILLEGAL_INSTRUCTION = {-4, 132, 3221225501}


def main() -> int:
    """Run all checks, print a summary, return 1 if anything failed."""
    failed = 0
    for name, cmd in CHECKS.items():
        if cmd[0] != PY and shutil.which(cmd[0]) is None:
            print(f"MISSING  {name}: '{cmd[0]}' not found (group not installed?)")
            failed += 1
            continue
        # check=False: a failing check is reported below, not raised as an exception.
        result = subprocess.run(cmd, capture_output=True, text=True, check=False)
        if result.returncode == 0:
            version = result.stdout.strip().splitlines()[-1]
            print(f"OK       {name}: {version}")
        elif result.returncode in ILLEGAL_INSTRUCTION:
            print(f"CPU      {name}: illegal instruction -> CPU too old for this build")
            failed += 1
        else:
            print(
                f"FAIL     {name} (code {result.returncode}): {result.stderr.strip()[:2000]}"
            )
            failed += 1
    print(f"\n{len(CHECKS) - failed}/{len(CHECKS)} checks passed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
