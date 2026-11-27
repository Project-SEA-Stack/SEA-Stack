#!/usr/bin/env python3
"""Compare OSWEC flap pitch against the frozen decay history."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "utilities"))
from compare_template import run_comparison
from sampled_history import HistoryGrid


def compare(title, status_name, limits):
    if len(sys.argv) != 3:
        sys.exit(f"Usage: {Path(sys.argv[0]).name} reference_file results_file")
    _, _, passed = run_comparison(
        sys.argv[1], sys.argv[2], title, "Flap Pitch (radians)",
        pass_criteria=limits, status_name=status_name, grid=HistoryGrid(0.03, 3, 13334, 26667),
    )
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(compare("OSWEC Decay Test - Flap Pitch", "oswec_decay", (1e-4, 0.02)))
