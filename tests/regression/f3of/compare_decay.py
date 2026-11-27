"""Fixed-grid F3OF decay checks for the three initial displacement conditions."""

import argparse
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "utilities"))
from compare_template import create_comparison_plot, write_status_file
from sampled_history import HistoryGrid, channel_errors, load_pair
import numpy as np


def compare(case, title, legacy_limits, plotted_channels):
    parser = argparse.ArgumentParser(description=title)
    parser.add_argument("reference", type=Path)
    parser.add_argument("result", type=Path)
    args = parser.parse_args()
    labels = ["Base Surge (m)", "Base Pitch (rad)", "Flap Fore Pitch (rad)", "Flap Aft Pitch (rad)"]
    grid = HistoryGrid(0.02, 5, 5001, 12000)
    try:
        reference, result = load_pair(args.reference, args.result)
        compared = grid.reference_window(reference, result)
        rms, maximum = channel_errors(reference[:, 1:], compared[:, 1:])
    except (ValueError, OSError, FloatingPointError) as error:
        print(error, file=sys.stderr)
        write_status_file(args.result.parent, case, "FAIL", note=str(error))
        return 1
    passed = True
    metrics = {"run_samples": len(result), "compared_samples": grid.short_samples}
    for i, label in enumerate(labels):
        limit = legacy_limits[i] * np.sqrt(grid.short_samples)
        ok = rms[i] <= limit
        values = {"rms": rms[i], "max_abs": maximum[i], "rms_limit": limit}
        if i in plotted_channels:
            # The historical plotted DOFs have an additional maximum-error gate.
            values["max_limit"] = 1e-6
            ok = ok and maximum[i] <= values["max_limit"]
            plot_title = title
            if len(plotted_channels) > 1:
                name = label.split(" (")[0]
                plot_title += f" - {name}"
                write_status_file(args.result.parent, f"{case}_{name.lower().replace(' ', '_')}",
                                  "PASS" if ok else "FAIL", values)
            create_comparison_plot(reference[:, [0, i + 1]], compared[:, [0, i + 1]],
                                   plot_title, args.result.parent / "plots", y_label=label,
                                   ref_file_path=str(args.reference), test_file_path=str(args.result), rms=rms[i])
        metrics[label] = values
        passed = passed and ok
        print(f"{label}: RMS {rms[i]:.6g}, maximum {maximum[i]:.6g}")
    write_status_file(args.result.parent, case, "PASS" if passed else "FAIL", metrics)
    return 0 if passed else 1
