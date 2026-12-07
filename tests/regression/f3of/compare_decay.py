"""Fixed-grid F3OF decay checks for the three initial displacement conditions."""

import argparse
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "utilities"))
from compare_template import create_comparison_plot
from sampled_history import HistoryGrid, channel_errors, load_pair
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "utilities"))
from comparison_verdict import Verdict  # noqa: E402
import numpy as np

# The F3OF decay tests write their histories with 4 decimals, so a reference and a result that
# differ by any amount can differ by one printed digit (1e-4) wherever a sample lies close to a
# rounding boundary. Under the default HHT/Newton settings the base surge in c1 differs between
# platforms by up to 1e-6 m (Newton tolerance level, 2e-7 of the 5 m amplitude), so the
# maximum-error gate allows one printed digit plus margin rather than requiring identical digits.
PRINTED_RESOLUTION = 1e-4
MAX_ABS_LIMIT = 1.5 * PRINTED_RESOLUTION


def compare(case, title, legacy_limits, plotted_channels):
    parser = argparse.ArgumentParser(description=title)
    parser.add_argument("reference", type=Path)
    parser.add_argument("result", type=Path)
    args = parser.parse_args()
    labels = ["Base Surge (m)", "Base Pitch (rad)", "Flap Fore Pitch (rad)", "Flap Aft Pitch (rad)"]
    grid = HistoryGrid(0.02, 5, 5001, 12000)
    verdict = Verdict(case, args.result.parent / f"{case}.status.json")
    try:
        reference, result = load_pair(args.reference, args.result)
        compared = grid.reference_window(reference, result)
        rms, maximum = channel_errors(reference[:, 1:], compared[:, 1:])
    except (ValueError, OSError, FloatingPointError) as error:
        print(error, file=sys.stderr)
        verdict.fail(str(error))
        return verdict.finish()
    verdict.info("run_samples", len(result))
    verdict.info("compared_samples", grid.short_samples)
    plots = []
    for i, label in enumerate(labels):
        limit = legacy_limits[i] * np.sqrt(grid.short_samples)
        values = {"rms": rms[i], "max_abs": maximum[i], "rms_limit": limit}
        checks = [("rms", rms[i], limit)]
        if i in plotted_channels:
            # The historical plotted DOFs have an additional maximum-error gate.
            values["max_limit"] = MAX_ABS_LIMIT
            checks.append(("max_abs", maximum[i], values["max_limit"]))
            plot_title = title
            if len(plotted_channels) > 1:
                name = label.split(" (")[0]
                plot_title += f" - {name}"
                sub_name = f"{case}_{name.lower().replace(' ', '_')}"
                sub = Verdict(sub_name, args.result.parent / f"{sub_name}.status.json")
                sub.metrics.update(values)
                for key, value, lim in checks:
                    sub.compare(key, value, max_value=lim, record=False)
                sub.finish()
            plots.append((i, label, plot_title))
        verdict.metrics[label] = values
        for key, value, lim in checks:
            verdict.compare(f"{label} {key}", value, max_value=lim, record=False)
        print(f"{label}: RMS {rms[i]:.6g}, maximum {maximum[i]:.6g}")
    code = verdict.finish()
    for i, label, plot_title in plots:
        try:
            create_comparison_plot(reference[:, [0, i + 1]], compared[:, [0, i + 1]],
                                   plot_title, args.result.parent / "plots", y_label=label,
                                   ref_file_path=str(args.reference), test_file_path=str(args.result), rms=rms[i])
        except Exception as error:
            print(f"Warning: plot for {label} not drawn ({error}); the verdict above stands")
    return code
