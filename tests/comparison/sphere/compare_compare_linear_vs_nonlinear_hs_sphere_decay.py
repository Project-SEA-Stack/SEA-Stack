#!/usr/bin/env python3
"""
Comparison script: linear vs nonlinear hydrostatics on sphere free decay.

Compares heave displacement from equilibrium between linear and nonlinear
hydrostatic methods for 1 m and 5 m drop amplitudes. Generates two plots only.
Informational (INFO); a missing or invalid result is a FAIL.

Comparison window: the whole run. The generator
(test_compare_linear_vs_nonlinear_hs_sphere_decay.cpp:41, 67-71, 149) steps
dt = 0.005 s while t <= GetSimDuration(30, 60) and records each step, so the
records start at t = dt.
"""

import sys
from pathlib import Path

sys.path.append(str(Path(__file__).parent.parent / "utilities"))
from compare_template_internal import (
    compute_norms,
    draw_plots,
    load_history,
    plot_comparison,
    status_verdict,
    step_loop_window,
)
from comparison_verdict import ComparisonInputError, align_window, sim_duration

TEST_NAME = "compare_linear_vs_nonlinear_hs_sphere_decay"
TIME_STEP = 0.005  # s, test_compare_linear_vs_nonlinear_hs_sphere_decay.cpp:41, 82

AMPLITUDES = [
    {"tag": "amp1m", "title": "1 m drop"},
    {"tag": "amp5m", "title": "5 m drop"},
]


def main():
    if len(sys.argv) != 2:
        print(f"Usage: {Path(__file__).name} <results_base_path>")
        sys.exit(1)

    base_dir = Path(sys.argv[1])
    output_dir = base_dir
    duration = sim_duration(30.0, 60.0)  # test_compare_linear_vs_nonlinear_hs_sphere_decay.cpp:149

    verdict = status_verdict(output_dir, TEST_NAME, informational=True)
    curves = []
    for amp in AMPLITUDES:
        tag = amp["tag"]
        try:
            time_a, signal_a = load_history(base_dir / f"{tag}_linear_heave.txt", f"{tag} linear heave")
            time_b, signal_b = load_history(base_dir / f"{tag}_nonlinear_heave.txt", f"{tag} nonlinear heave")
            window = step_loop_window(time_a, TIME_STEP, duration, TIME_STEP, f"{tag} linear heave")
            _, a, b = align_window(time_a, signal_a, time_b, signal_b, window, f"{tag}: linear vs nonlinear")
        except ComparisonInputError as e:
            verdict.fail(str(e))
            continue

        l2, linf = compute_norms(a, b)
        verdict.info(f"{tag}_heave_l2", l2)
        verdict.info(f"{tag}_heave_linf", linf)
        curves.append((amp, time_a, signal_a, signal_b))
        print(f"  {tag}: L2={l2:.4e}, Linf={linf:.4e}")

    code = verdict.finish()

    def plots():
        for amp, time_a, signal_a, signal_b in curves:
            plot_comparison(
                time_a,
                signal_a,
                signal_b,
                label_a="Linear",
                label_b="Nonlinear",
                title=f"{TEST_NAME}: Heave ({amp['title']})",
                y_label="Heave displacement from equilibrium (m)",
                output_path=output_dir / "plots" / f"{amp['tag']}_heave_comparison.png",
            )

    draw_plots(plots)
    print(f"\nComparison complete. Status written to {output_dir}")
    sys.exit(code)


if __name__ == "__main__":
    main()
