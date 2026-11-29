#!/usr/bin/env python3
"""
Comparison script: kPolar vs kCartesian excitation interpolation
on sphere irregular waves.

This is an informational comparison (no hard pass/fail threshold).

Comparison window: SKIP_TIME to the end of the run. The generator
(test_compare_excitation_irf_vs_fd_sphere_irreg.cpp:39-41, 92) steps
dt = 0.015 s while t <= GetSimDuration(300, 600) and records each step.
"""

import sys
from pathlib import Path

sys.path.append(str(Path(__file__).parent.parent / "utilities"))
from compare_template_internal import run_internal_comparison, step_loop_window
from comparison_verdict import sim_duration

SKIP_TIME = 60.0  # s, after the 60 s ramp
TIME_STEP = 0.015  # s, test_compare_excitation_irf_vs_fd_sphere_irreg.cpp:39


def main():
    if len(sys.argv) != 2:
        print("Usage: compare_compare_excitation_irf_vs_fd_sphere_irreg.py <results_base_path>")
        sys.exit(1)

    base_dir = Path(sys.argv[1])
    file_a = base_dir / "polar.txt"
    file_b = base_dir / "cartesian.txt"
    duration = sim_duration(300.0, 600.0)  # test_compare_excitation_irf_vs_fd_sphere_irreg.cpp:41

    l2, linf, code = run_internal_comparison(
        str(file_a), str(file_b),
        test_name="compare_excitation_irf_vs_fd_sphere_irreg",
        label_a="kPolar (legacy)",
        label_b="kCartesian (improved)",
        y_label="Heave (m)",
        window=lambda t: step_loop_window(t, SKIP_TIME, duration, TIME_STEP, "kPolar (legacy) result"),
        skip_time=SKIP_TIME,
    )

    print(f"\nComparison complete: L2={l2:.4e}, Linf={linf:.4e}")
    sys.exit(code)

if __name__ == '__main__':
    main()
