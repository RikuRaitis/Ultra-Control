"""Summary of a saved plot recording (plotter/recording.py).

    py -3 -m denso_robot_ui.tools.plot_report            # The newest recording.
    py -3 -m denso_robot_ui.tools.plot_report <folder>   # A given one.

Prints sampling, measured time against the estimate, deviation from the planned pen-down
path and pen speed while drawing, and writes analysis.csv into the folder.
"""
import argparse
import json
import sys
from pathlib import Path

from ..logging_setup import LOG_DIR
from ..plotter.recording import analyse


def newest(root):
    folders = sorted((p for p in Path(root).glob("*") if (p / "feedback.csv").exists()),
                     key=lambda p: p.stat().st_mtime)
    return folders[-1] if folders else None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("folder", nargs="?", help="recording folder (default: the newest in logs/plots)")
    args = parser.parse_args(argv)
    folder = Path(args.folder) if args.folder else newest(LOG_DIR / "plots")
    if folder is None or not (folder / "feedback.csv").exists():
        print("No recording found. Plots on the real robot are saved under", LOG_DIR / "plots")
        return 1
    print(folder)
    print(json.dumps(analyse(folder), indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
