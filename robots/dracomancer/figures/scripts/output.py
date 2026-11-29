"""Default output folders for the offline figure scripts.

Generated figures go to figures/yyyyMMdd_HHmmss_<name>_<commitID>/ so each run
records when and from which source revision it was produced.
"""

import datetime
import os
import subprocess


FIGURES = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def commit_id():
    """Return the short HEAD commit, or "nogit" outside a Git checkout."""
    try:
        return subprocess.run(
            ["git", "rev-parse", "--short=8", "HEAD"], cwd=FIGURES,
            capture_output=True, check=True, text=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "nogit"


def figure_dir(name):
    """Build (but do not create) a new dated output folder under figures/."""
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    return os.path.join(FIGURES, "%s_%s_%s" % (stamp, name, commit_id()))
