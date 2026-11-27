#!/usr/bin/env python3
"""Compare imported-wave sphere heave against its frozen same-method history."""

import sys
from pathlib import Path

sys.path.append(str(Path(__file__).parent.parent / "utilities"))
from compare_template import run_comparison
from sampled_history import HistoryGrid

if __name__ == '__main__':
    if len(sys.argv) != 3:
        sys.exit(f"Usage: {Path(__file__).name} reference_file results_file")

    _, _, passed = run_comparison(
        sys.argv[1], sys.argv[2], "Sphere Irregular Waves with ETA Import", "Heave (m)",
        executable_patterns=["test_sphere_irreg_waves_eta", "sphere_irreg_waves_eta"],
        pass_criteria=(1e-4, 0.02),  # Same fixed-grid limits as ordinary irregular-wave heave.
        status_name="sphere_irreg_waves_eta", grid=HistoryGrid(0.015, 2, 40001, 80000),
        note="Compared with the frozen DFT-path displacement history; not a measure of DFT reconstruction error."
    )

    sys.exit(0 if passed else 1)
