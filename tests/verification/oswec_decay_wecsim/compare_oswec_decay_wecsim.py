#!/usr/bin/env python3
"""
OSWEC Decay WEC-Sim Verification -- compare SEA-Stack pitch decay against
WEC-Sim reference data.

Comparison window: COMPARISON_WINDOW, from the first recorded step
(dt = 0.03 s) to 400 s, the end of the short run GetSimDuration(400, 800)
(test_oswec_decay_wecsim.cpp:79-81, 143-146) and of the WEC-Sim record.
Both histories are interpolated linearly onto a uniform grid of
min(reference samples, SEA-Stack samples) points spanning the window.

Usage (called automatically by CTest):
    python compare_oswec_decay_wecsim.py <normalized_dir> <results_file>
"""

import sys
import os
from pathlib import Path

sys.path.append(os.path.join(os.path.dirname(__file__), '../../regression/utilities'))
from compare_template import create_comparison_plot

import numpy as np

from comparison_verdict import ComparisonInputError, Verdict, align_window, history, require_file

sys.path.append(os.path.join(os.path.dirname(__file__), '../../../data/verification'))
from normalize_utils import load_and_normalize

# Two-tier cross-code tolerances: PASS (tight) / WARN (loose) / FAIL (beyond loose).
PITCH_TOL_PASS = (1e-2, 0.2)   # (L2, Linf) in radians
PITCH_TOL_WARN = (5e-2, 0.5)

COMPARISON_WINDOW = (0.03, 400.0)  # s, see the module docstring


def load_seastack(results_file):
    require_file(results_file, "SEA-Stack result")
    try:
        data = np.loadtxt(results_file, skiprows=1, ndmin=2)
    except ValueError as e:
        raise ComparisonInputError(f"SEA-Stack result: cannot read {results_file} ({e})") from e
    if data.shape[1] < 2:
        raise ComparisonInputError(f"SEA-Stack result: {results_file} has fewer than 2 columns")
    return history(data[:, 0], data[:, 1], "SEA-Stack result")


def load_reference(ref_file):
    t, cols, meta = load_and_normalize(require_file(ref_file, "WEC-Sim reference"))
    if not meta['units'].startswith('s,'):
        raise ComparisonInputError(f"WEC-Sim reference: unexpected time unit in {ref_file}")
    return history(t, cols[:, 0], "WEC-Sim reference")


def resample_on_window(t_ref, y_ref, t_test, y_test, window):
    """Both signals on a uniform grid of min(len(t_ref), len(t_test)) points
    spanning the declared window; each history must cover the window."""
    t_common = np.linspace(window[0], window[1], min(len(t_ref), len(t_test)))
    return align_window(t_ref, y_ref, t_test, y_test, window, "OSWEC pitch decay", grid=t_common)


def main():
    if len(sys.argv) < 3:
        print(f"Usage: {sys.argv[0]} <normalized_dir> <results_file>")
        sys.exit(1)

    normalized_dir = Path(sys.argv[1])
    results_file = Path(sys.argv[2])
    output_dir = results_file.parent / "plots"
    verdict = Verdict("oswec_decay_wecsim", results_file.parent / "oswec_decay_wecsim.status.json")

    ref_file = normalized_dir / "wecsim" / "pitch_decay.txt"
    try:
        t_test, y_test = load_seastack(results_file)
        print(f"SEA-Stack data: {len(t_test)} points, t=[{t_test[0]:.2f}, {t_test[-1]:.2f}]")
        t_ref, y_ref = load_reference(ref_file)
        print(f"WEC-Sim reference: {len(t_ref)} points, t=[{t_ref[0]:.2f}, {t_ref[-1]:.2f}]")
        t_common, y_ref_i, y_test_i = resample_on_window(t_ref, y_ref, t_test, y_test, COMPARISON_WINDOW)
    except ComparisonInputError as e:
        verdict.fail(str(e))
        sys.exit(verdict.finish())

    err = y_ref_i - y_test_i
    l2 = np.linalg.norm(err) / len(err)
    linf = np.linalg.norm(err, np.inf)

    # PASS within the tight limits, WARN within the loose ones, FAIL beyond.
    verdict.compare("l2_norm", float(l2), max_value=PITCH_TOL_WARN[0], warn_max=PITCH_TOL_PASS[0])
    verdict.compare("linf_norm", float(linf), max_value=PITCH_TOL_WARN[1], warn_max=PITCH_TOL_PASS[1])
    verdict.info("tol_pass_l2", PITCH_TOL_PASS[0])
    verdict.info("tol_warn_l2", PITCH_TOL_WARN[0])

    print(f"Pitch decay: L2={l2:.2e} (pass {PITCH_TOL_PASS[0]:.0e} / warn {PITCH_TOL_WARN[0]:.0e}), "
          f"Linf={linf:.2e} (pass {PITCH_TOL_PASS[1]:.0e} / warn {PITCH_TOL_WARN[1]:.0e})")
    code = verdict.finish()

    ref_data  = np.column_stack([t_common, y_ref_i])
    test_data = np.column_stack([t_common, y_test_i])
    try:
        output_dir.mkdir(parents=True, exist_ok=True)
        create_comparison_plot(
            ref_data, test_data,
            test_name="OSWEC Decay Verification - Pitch",
            output_dir=str(output_dir),
            ref_file_path=str(ref_file),
            test_file_path=str(results_file),
            y_label="Pitch (rad)",
            ref_label="WEC-Sim",
        )
    except Exception as e:
        print(f"Warning: comparison plot generation failed ({e}); the verdict above stands")

    sys.exit(code)


if __name__ == '__main__':
    main()
