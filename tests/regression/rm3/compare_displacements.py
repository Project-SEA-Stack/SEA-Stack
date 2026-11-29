"""RM3 displacement histories: full-run coverage and frozen-reference comparison."""

import argparse
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "utilities"))
from compare_template import create_comparison_plot, format_path
from sampled_history import HistoryGrid, channel_errors
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "utilities"))
from comparison_verdict import Verdict  # noqa: E402
import numpy as np


def read_history(path, channels):
    with path.open() as stream:
        # Field widths in the text exporter do not guarantee whitespace between labels.
        header = "".join(stream.readline().split())
        expected = "".join(("Time (s)" + "".join(channels)).split())
        if header != expected:
            raise ValueError(f"{path}: expected time followed by {', '.join(channels)}")
        return np.loadtxt(stream, ndmin=2)


def compare(case, title, channels, long_samples):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("result", type=Path)
    args = parser.parse_args()
    reference_samples = 4000  # Published RM3 displacement references: 0.01–40.00 s.
    grid = HistoryGrid(0.01, len(channels) + 1, reference_samples, long_samples)
    verdict = Verdict(case, args.result.parent / f"{case}.status.json")
    try:
        reference = read_history(args.reference, channels)
        result = read_history(args.result, channels)
        compared = grid.reference_window(reference, result)
        rms, maximum = channel_errors(reference[:, 1:], compared[:, 1:])
    except (OSError, ValueError, FloatingPointError) as error:
        print(error, file=sys.stderr)
        verdict.fail(str(error))
        return verdict.finish()
    rms_limit = 1e-4 * np.sqrt(reference_samples)  # Equivalent fixed-grid legacy bound.
    for name, value in (("run_samples", len(result)), ("compared_samples", reference_samples),
                        ("last_compared_time_s", reference[-1, 0]), ("last_run_time_s", result[-1, 0]),
                        ("rms_limit_m", rms_limit), ("max_limit_m", 0.02)):
        verdict.info(name, value)
    for i, label in enumerate(channels):
        name = label.split(" (")[0]
        verdict.metrics[name] = {"rms_m": rms[i], "max_abs_m": maximum[i]}
        verdict.compare(f"{name} rms_m", rms[i], max_value=rms_limit, record=False)
        verdict.compare(f"{name} max_abs_m", maximum[i], max_value=0.02, record=False)
        print(f"{name}: RMS {rms[i]:.8g} m, maximum {maximum[i]:.8g} m")
    code = verdict.finish()
    print(f"Run through {result[-1, 0]:g} s; reference comparison through {reference[-1, 0]:g} s.")
    for i, label in enumerate(channels):
        name = label.split(" (")[0]
        try:
            create_comparison_plot(
                reference[:, [0, i + 1]], compared[:, [0, i + 1]],
                f"{title} - {name}", args.result.parent / "plots",
                ref_file_path=format_path(str(args.reference)), test_file_path=format_path(str(args.result)),
                y_label=label, rms=rms[i],
            )
        except Exception as error:
            print(f"Warning: plot for {name} not drawn ({error}); the verdict above stands")
    return code
