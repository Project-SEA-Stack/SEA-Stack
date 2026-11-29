#!/usr/bin/env python3
"""
F3OF Decay Multi-Code Verification -- compare SEA-Stack Decay C1/Decay C3 decay
results against multi-code reference data (INW, WSM, WDN, PDS).

Every result file and every reference listed in REFERENCE_SOURCES is required
for each signal; a missing or invalid one is a FAIL.

Comparison window: from the first recorded step to the end of the run. The
generator (test_f3of_decay_multicode.cpp:56-58, 119-121, 141-143, 203-205)
steps dt = 0.02 s while t <= 400 s and records each step, so the record runs
from t = dt to the step that ends the loop (within one step after 400 s).
Both histories are interpolated linearly onto a uniform grid of
min(reference samples, SEA-Stack samples) points spanning the window.

Usage (called automatically by CTest):
    python compare_f3of_decay_multicode.py <normalized_dir> <results_file>

    results_file is the base path; per-decay files are at
    <results_dir>/results_f3of_decay_multicode_decay_c1.txt, _decay_c3.txt
"""

import sys
import os
from pathlib import Path

sys.path.append(os.path.join(os.path.dirname(__file__), '../../regression/utilities'))
from compare_template import create_comparison_plot

import numpy as np

from comparison_verdict import ComparisonInputError, Verdict, align_window, history, require_coverage, require_file

sys.path.append(os.path.join(os.path.dirname(__file__), '../../../data/verification'))
from normalize_utils import load_and_normalize

# Two-tier cross-code tolerances: PASS / WARN / FAIL.
# F3OF uses relaxed thresholds: different reference codes produce different results,
# so we accept good visual agreement rather than tight metric match.
F3OF_TOL_PASS = (0.35, 5.0)   # L2, Linf — relaxed for multicode variation
F3OF_TOL_WARN = (0.6, 8.0)

TIME_STEP = 0.02       # s, test_f3of_decay_multicode.cpp:56, 141
RUN_DURATION = 400.0   # s, test_f3of_decay_multicode.cpp:58, 143

# Decay tests and their signals for comparison (each decay can have multiple signals)
DT_CONFIGS = {
    'decay_c1': [
        {'primary_col': 1, 'primary_name': 'surge', 'primary_unit': 'm'},
    ],
    'decay_c3': [
        {'primary_col': 3, 'primary_name': 'flap_fore', 'primary_unit': 'rad'},
        {'primary_col': 4, 'primary_name': 'flap_aft', 'primary_unit': 'rad'},
    ],
}

# Reference source directories and display names for plots
CODE_DISPLAY_NAMES = {'inw': 'InWave', 'wsm': 'WEC-Sim', 'wdn': 'WaveDyn'}
REFERENCE_SOURCES = [
    ('inw', F3OF_TOL_PASS, F3OF_TOL_WARN),
    ('wsm', F3OF_TOL_PASS, F3OF_TOL_WARN),
    ('wdn', F3OF_TOL_PASS, F3OF_TOL_WARN),
]


def load_seastack_dt(filepath):
    """Load SEA-Stack DT output (Time, Surge, Pitch, FlapFore, FlapAft), validated."""
    what = f"SEA-Stack result {filepath.name}"
    require_file(filepath, what)
    try:
        data = np.loadtxt(filepath, skiprows=1, ndmin=2)
    except ValueError as e:
        raise ComparisonInputError(f"{what}: cannot read {filepath} ({e})") from e
    if data.shape[1] < 5:
        raise ComparisonInputError(f"{what}: expected 5 columns, found {data.shape[1]}")
    history(data[:, 0], data[:, 1:5], what)
    return data


def run_window(t_test, what):
    """(first step, last step) of the run; the record must cover [dt, 400 s]
    and end within one step after 400 s."""
    require_coverage(t_test, (TIME_STEP, RUN_DURATION), what)
    end = float(t_test[-1])
    if end > RUN_DURATION + TIME_STEP * (1.0 + 1e-6):
        raise ComparisonInputError(f"{what}: the record ends at {end:g} s, more than one step after "
                                   f"{RUN_DURATION:g} s")
    return (TIME_STEP, end)


def get_reference_dt_name(dt_name):
    """Map new decay_c names to legacy dt names for reference data files."""
    mapping = {'decay_c1': 'dt1', 'decay_c3': 'dt3'}
    return mapping.get(dt_name, dt_name)


def load_reference_signal(ref_dir, source, dt_name, signal_name):
    """Load a reference signal file via the normalization layer."""
    # Convert new decay_c names to legacy dt names for reference data files
    ref_dt_name = get_reference_dt_name(dt_name)
    filename = f"{ref_dt_name}_{signal_name}.txt"
    ref_file = ref_dir / source / filename
    what = f"{source} reference {filename}"
    t, cols, meta = load_and_normalize(require_file(ref_file, what))
    if not meta['units'].startswith('s,'):
        raise ComparisonInputError(f"{what}: unexpected time unit")
    return history(t, cols[:, 0], what)


def resample_on_window(t_ref, y_ref, t_test, y_test, window, what):
    """Both signals on a uniform grid of min(len(t_ref), len(t_test)) points
    spanning the declared window; each history must cover the window."""
    t_common = np.linspace(window[0], window[1], min(len(t_ref), len(t_test)))
    return align_window(t_ref, y_ref, t_test, y_test, window, what, grid=t_common)


def main():
    if len(sys.argv) < 3:
        print(f"Usage: {sys.argv[0]} <normalized_dir> <results_file>")
        sys.exit(1)

    normalized_dir = Path(sys.argv[1])
    results_file = Path(sys.argv[2])
    results_dir = results_file.parent
    base_name = results_file.stem
    output_dir = results_dir / "plots"
    verdict = Verdict("f3of_decay_multicode", results_dir / "f3of_decay_multicode.status.json")
    plot_jobs = []

    for dt_name, signal_configs in DT_CONFIGS.items():
        dt_file = results_dir / f"{base_name}_{dt_name}.txt"
        try:
            data = load_seastack_dt(dt_file)
            t_test = data[:, 0]
            window = run_window(t_test, dt_file.name)
        except ComparisonInputError as e:
            verdict.fail(str(e))
            continue

        for dt_cfg in signal_configs:
            y_test = data[:, dt_cfg['primary_col']]
            signal_name = dt_cfg['primary_name']
            print(f"\n{dt_name.upper()} ({signal_name}): {len(t_test)} points, "
                  f"t=[{t_test[0]:.2f}, {t_test[-1]:.2f}]")

            overlay_sources = {'SEA-Stack': (t_test, y_test)}

            for source, tol_pass, tol_warn in REFERENCE_SOURCES:
                what = f"{dt_name} {signal_name} vs {source}"
                try:
                    t_ref, y_ref = load_reference_signal(normalized_dir, source, dt_name, signal_name)
                    t_common, y_ref_i, y_test_i = resample_on_window(t_ref, y_ref, t_test, y_test, window, what)
                except ComparisonInputError as e:
                    verdict.fail(str(e))
                    continue

                display_name = CODE_DISPLAY_NAMES.get(source, source)
                overlay_sources[display_name] = (t_ref, y_ref)

                err = y_ref_i - y_test_i
                l2 = np.linalg.norm(err) / len(err)
                linf = np.linalg.norm(err, np.inf)

                # PASS within the tight limits, WARN within the loose ones, FAIL beyond.
                key = f"{dt_name}_{signal_name}_{source}"
                verdict.compare(f"{key}_l2", float(l2), max_value=tol_warn[0], warn_max=tol_pass[0])
                verdict.compare(f"{key}_linf", float(linf), max_value=tol_warn[1], warn_max=tol_pass[1])
                print(f"  vs {source}: L2={l2:.2e} (pass {tol_pass[0]:.0e} / warn {tol_warn[0]:.0e}), "
                      f"Linf={linf:.2e} (pass {tol_pass[1]:.0e} / warn {tol_warn[1]:.0e})")

            plot_jobs.append((dt_name, dt_cfg, signal_name, t_test, y_test, window, overlay_sources))

    code = verdict.finish()

    # Plots after the verdict: first available reference as primary; others as extra overlays
    for dt_name, dt_cfg, signal_name, t_test, y_test, window, overlay_sources in plot_jobs:
        ref_sources = [s for s in REFERENCE_SOURCES
                       if CODE_DISPLAY_NAMES.get(s[0], s[0]) in overlay_sources]
        if not ref_sources:
            continue
        primary_display = CODE_DISPLAY_NAMES.get(ref_sources[0][0], ref_sources[0][0])
        t_ref, y_ref = overlay_sources[primary_display]
        try:
            output_dir.mkdir(parents=True, exist_ok=True)
            t_c, y_ref_i, y_test_i = resample_on_window(t_ref, y_ref, t_test, y_test, window, primary_display)
            ref_data  = np.column_stack([t_c, y_ref_i])
            test_data = np.column_stack([t_c, y_test_i])
            extra = {}
            for name, (t_src, y_src) in overlay_sources.items():
                if name in ('SEA-Stack', primary_display):
                    continue
                tc, yi, _ = resample_on_window(t_src, y_src, t_test, y_test, window, name)
                extra[name] = np.column_stack([tc, yi])
            create_comparison_plot(
                ref_data, test_data,
                test_name=f"F3OF {dt_name.upper()} Verification - {signal_name}",
                output_dir=str(output_dir),
                ref_file_path=str(normalized_dir),
                test_file_path=str(results_dir),
                y_label=f"{signal_name} ({dt_cfg['primary_unit']})",
                ref_label=primary_display,
                extra_sources=extra if extra else None,
            )
        except Exception as e:
            print(f"  Warning: comparison plot failed ({e}); the verdict above stands")

    sys.exit(code)


if __name__ == '__main__':
    main()
