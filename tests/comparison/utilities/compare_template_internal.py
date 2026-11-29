#!/usr/bin/env python3
"""
SEA-Stack Internal Method Comparison Template

Shared utilities for comparing two SEA-Stack methods against each other
(e.g. IRF convolution vs frequency-domain excitation). These comparisons
do NOT use external reference data; they compare two outputs produced by
different code paths within the same simulation run.

Usage:
    from compare_template_internal import run_internal_comparison

Every comparison decides its status through comparison_verdict.Verdict
(tests/utilities), which writes <results dir>/status.json before any plot is
drawn and returns the exit code. Two histories are aligned only through
comparison_verdict.align_window, over a window declared by the case.
"""

import math
import sys
from pathlib import Path

# CTest SKIP_RETURN_CODE 77 — see tests/*/CMakeLists.txt SEASTACK_SKIP_MISSING_PYTHON_DEPS.
try:
    import numpy as np
except ImportError:
    print("Error: numpy is required but not installed. Please install it with: pip install numpy")
    sys.exit(77)

try:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    HAS_MATPLOTLIB = True
except ImportError:
    HAS_MATPLOTLIB = False

# Shared verdict rule and plotting helpers (tests/utilities)
sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent / "utilities"))
from comparison_verdict import (  # noqa: E402
    ComparisonInputError,
    Verdict,
    align_window,
    history,
    require_coverage,
    require_file,
)

try:
    from plot_helpers import (
        apply_modern_style,
        create_standard_figure,
        build_info_panel,
        build_system_panel,
        build_error_metrics_panel,
        build_data_stats_panel,
        build_simulation_summary_panel,
        compute_error_metrics,
        extract_units_from_label,
        SERIES_STYLES,
        AXIS_STYLE,
        FIGURE_DPI,
    )
    HAS_PLOT_HELPERS = True
except ImportError:
    HAS_PLOT_HELPERS = False


def compute_norms(a, b, skip_time=0.0, time=None):
    """Compute L2 and Linf norms between two signals.

    Args:
        a, b:       1-D arrays of equal length.
        skip_time:  Skip initial transient period (requires time array).
        time:       Optional time array for transient skipping.

    Returns:
        (l2_norm, linf_norm)
    """
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)

    if time is not None and skip_time > 0:
        mask = np.asarray(time) >= skip_time
        a, b = a[mask], b[mask]

    diff = a - b
    l2 = np.sqrt(np.mean(diff ** 2))
    linf = np.max(np.abs(diff))
    return l2, linf


def compute_phase_error(a, b, omega, time, skip_time=0.0):
    """Estimate phase error between two quasi-sinusoidal signals.

    Uses Fourier projection at the dominant frequency.
    """
    if skip_time > 0:
        mask = time >= skip_time
        a, b, time = a[mask], b[mask], time[mask]

    a_cos = 2.0 * np.mean(a * np.cos(omega * time))
    a_sin = 2.0 * np.mean(a * np.sin(omega * time))
    b_cos = 2.0 * np.mean(b * np.cos(omega * time))
    b_sin = 2.0 * np.mean(b * np.sin(omega * time))

    phase_a = np.arctan2(a_sin, a_cos)
    phase_b = np.arctan2(b_sin, b_cos)
    return phase_b - phase_a


def status_verdict(output_dir, test_name, *, informational=False):
    """Verdict that writes <output_dir>/status.json, the file the comparison report reads."""
    return Verdict(test_name, Path(output_dir) / "status.json", informational=informational)


def write_comparison_status(output_dir, test_name, metrics, passed=None, *, warning=False, comparisons=0):
    """Write status.json for an internal comparison through Verdict; returns the exit code.

    Without `passed` the comparison is informational: INFO, or WARN when
    `warning` is set. A `passed` result counts only when `comparisons` (the
    number of comparisons it summarises) is at least one; otherwise it is a
    FAIL. Every metric must be finite. New scripts should record their
    comparisons on a Verdict directly.
    """
    verdict = status_verdict(output_dir, test_name, informational=passed is None)
    for name, value in metrics.items():
        verdict.info(name, value)
    if passed is not None:
        if comparisons < 1:
            verdict.fail("a pass/fail result was reported without an executed comparison")
        else:
            verdict.require(bool(passed), f"{test_name}: {comparisons} comparison(s)")
    elif warning:
        verdict.compare("guideline_exceeded", 1.0, warn_max=0.0, record=False)
    return verdict.finish()


def load_history(path, what, columns=(1,), comments='#'):
    """Time and value columns of a whitespace-separated result file, validated.

    Returns (t, y) with y of shape (n,) for one column or (n, len(columns)).
    Raises ComparisonInputError if the file is missing, unreadable, empty,
    non-finite or not strictly increasing in time.
    """
    path = require_file(path, what)
    try:
        data = np.loadtxt(path, comments=comments, ndmin=2)
    except ValueError as e:
        raise ComparisonInputError(f"{what}: cannot read {path} ({e})") from e
    if data.shape[0] == 0 or data.shape[1] <= max(columns):
        raise ComparisonInputError(f"{what}: {path} has no rows or fewer than {max(columns) + 1} columns")
    values = data[:, columns[0]] if len(columns) == 1 else data[:, list(columns)]
    return history(data[:, 0], values, what)


def load_table(path, what, n_columns=None, comments='#'):
    """A finite, non-empty numeric table (e.g. reference coefficients), one row per entry.

    Raises ComparisonInputError if the file is missing, unreadable, empty,
    non-finite or (when `n_columns` is given) has a different number of columns.
    """
    path = require_file(path, what)
    try:
        table = np.loadtxt(path, comments=comments, ndmin=2)
    except ValueError as e:
        raise ComparisonInputError(f"{what}: cannot read {path} ({e})") from e
    if table.shape[0] == 0 or (n_columns is not None and table.shape[1] != n_columns):
        raise ComparisonInputError(f"{what}: expected a non-empty table of {n_columns} columns in {path}")
    if not np.isfinite(table).all():
        raise ComparisonInputError(f"{what}: non-finite value in {path}")
    return table


def step_loop_window(times, start, duration, dt, what):
    """Comparison window of a record written by a generator loop of the form

        while (system.GetChTime() <= duration) { system.DoStepDynamics(dt); record(); }

    The record must cover [start, duration]. Such a loop also writes the step
    that ends it, so the last sample lies after `duration` by at most one step
    `dt`; the window ends at that sample. Returns (start, end) [s].
    """
    require_coverage(times, (start, duration), what)
    end = float(times[-1])
    if end > duration + dt * (1.0 + 1e-6):
        raise ComparisonInputError(
            f"{what}: the record ends at {end:g} s, more than one step ({dt:g} s) after the configured "
            f"end {duration:g} s; it is not from this configuration")
    return (float(start), end)


def require_fit_window(times, end, n_periods, omega, dt, what):
    """Require a record to cover the last `n_periods` wave periods before the
    generator's configured end time `end` [s], to within one time step `dt`.

    The steady-state fits keep their existing selection (the last n_periods
    of the record); this check makes sure that selection is the declared one.
    """
    period = 2.0 * math.pi / omega
    require_coverage(times, (end - n_periods * period, end), what, tolerance=dt)
    if times[-1] > end + dt:
        raise ComparisonInputError(
            f"{what}: the record ends at {times[-1]:g} s, after the configured end {end:g} s; "
            "it is not from this configuration")


def draw_plots(draw):
    """Draw plots after the verdict has been written; a plotting error does not change it."""
    try:
        draw()
    except Exception as e:  # noqa: BLE001 - any plotting failure leaves the verdict as written
        print(f"Warning: plots not drawn ({type(e).__name__}: {e}); the verdict above stands")


def plot_comparison(time, signal_a, signal_b, *, label_a, label_b,
                    title, y_label, output_path, skip_time=0.0, test_name_full=None):
    """Generate overlay + difference comparison plot with standardized LAYOUT.
    
    Args:
        time: Time array (1D)
        signal_a: Signal array A (1D)
        signal_b: Signal array B (1D)
        label_a: Label for signal A
        label_b: Label for signal B
        title: Plot title
        y_label: Y-axis label (e.g., "Heave (m)")
        output_path: Path to save the plot
        skip_time: Skip initial transient period (seconds)
        test_name_full: Optional full test name for info panel (defaults to extracting from title)
    """
    if not HAS_MATPLOTLIB:
        return
    
    if not HAS_PLOT_HELPERS:
        # Fallback to basic plotting if helpers not available
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8), sharex=True,
                                        gridspec_kw={'height_ratios': [3, 1]})
        
        ax1.plot(time, signal_a, label=label_a, linewidth=1.0)
        ax1.plot(time, signal_b, label=label_b, linewidth=1.0, linestyle='--')
        if skip_time > 0:
            ax1.axvline(skip_time, color='gray', linestyle=':', alpha=0.5, label='Skip boundary')
        ax1.set_ylabel(y_label)
        ax1.set_title(title)
        ax1.legend()
        ax1.grid(True, alpha=0.3)
        
        diff = np.asarray(signal_b) - np.asarray(signal_a)
        ax2.plot(time, diff, color='red', linewidth=0.8)
        ax2.set_ylabel('Difference')
        ax2.set_xlabel('Time (s)')
        ax2.grid(True, alpha=0.3)
        
        plt.tight_layout()
        Path(output_path).parent.mkdir(parents=True, exist_ok=True)
        plt.savefig(str(output_path), dpi=150)
        plt.close()
        return
    
    # Convert signals to Nx2 arrays for compatibility with shared helpers
    data_a = np.column_stack([time, signal_a])
    data_b = np.column_stack([time, signal_b])
    
    # Clip to common time range if needed
    from plot_helpers import clip_to_common_time
    data_a, data_b = clip_to_common_time(data_a, data_b)
    
    # Extract time and signals after clipping
    time_clipped = data_a[:, 0]
    signal_a_clipped = data_a[:, 1]
    signal_b_clipped = data_b[:, 1]
    
    # Compute error metrics using shared helper
    l2_norm, linf_norm, max_error, mean_error = compute_error_metrics(data_a, data_b)
    
    # Create standard figure with LAYOUT
    fig, ax_main, ax_error = create_standard_figure(title)
    
    # Build metadata panels
    test_name = test_name_full if test_name_full else title.split(':')[0] if ':' in title else title
    build_info_panel(fig, test_name, label_a, label_b)
    build_system_panel(fig)
    
    units = extract_units_from_label(y_label)
    build_data_stats_panel(fig, data_a, data_b, label_a, label_b, units)
    build_simulation_summary_panel(fig, data_a, data_b)
    
    metrics_dict = {
        'l2_norm': l2_norm,
        'linf_norm': linf_norm,
        'max_error': max_error,
        'mean_error': mean_error
    }
    build_error_metrics_panel(fig, metrics_dict)
    
    # Plot main comparison
    style_a = SERIES_STYLES['primary'].copy()
    style_a['label'] = label_a
    ax_main.plot(time_clipped, signal_a_clipped, **style_a)
    
    style_b = SERIES_STYLES['secondary'].copy()
    style_b['label'] = label_b
    ax_main.plot(time_clipped, signal_b_clipped, **style_b)
    
    if skip_time > 0:
        skip_style = SERIES_STYLES['skip_boundary']
        ax_main.axvline(skip_time, **skip_style)
    
    ax_main.set_xlabel('Time (s)', **AXIS_STYLE['xlabel'])
    ax_main.set_ylabel(y_label, **AXIS_STYLE['ylabel'])
    ax_main.set_title(title, **AXIS_STYLE['title'])
    ax_main.legend(fontsize=9, framealpha=0.9, loc='best')
    apply_modern_style(ax_main)
    
    # Plot error (difference)
    diff = signal_b_clipped - signal_a_clipped
    error_style = SERIES_STYLES['error'].copy()
    error_style['label'] = f'Error ({label_b} - {label_a})'
    ax_error.plot(time_clipped, diff, **error_style)
    ax_error.axhline(y=0, color='#6c757d', linestyle='-', alpha=0.4, linewidth=1)
    
    error_y_label = f'Error ({units})' if units else 'Error'
    ax_error.set_xlabel('Time (s)', **AXIS_STYLE['xlabel'])
    ax_error.set_ylabel(error_y_label, **AXIS_STYLE['ylabel'])
    ax_error.set_title('Error Analysis', **AXIS_STYLE['title_error'])
    ax_error.legend(fontsize=9, framealpha=0.9, loc='best')
    apply_modern_style(ax_error)
    
    # Save plot
    Path(output_path).parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(str(output_path), dpi=FIGURE_DPI, bbox_inches='tight', facecolor='white', edgecolor='none')
    plt.close()


def run_internal_comparison(results_file_a, results_file_b, *,
                            test_name, label_a, label_b, y_label,
                            window, skip_time=0.0, thresholds=None):
    """Run a full internal method comparison.

    Args:
        results_file_a, results_file_b: Paths to result text files (time, value).
        test_name:    Test identifier for status file and plots.
        label_a:      Legend label for method A.
        label_b:      Legend label for method B.
        y_label:      Y-axis label for comparison plot.
        window:       Function (t_a) -> declared comparison window (start, end) [s],
                      e.g. a step_loop_window() of the generator. Both records
                      must cover it; B is compared on the samples of A in it.
        skip_time:    Initial transient excluded from the window [s] (plot marker).
        thresholds:   Optional (l2_max, linf_max) tuple for pass/fail; without
                      it the comparison is informational (INFO).

    Returns:
        (l2_norm, linf_norm, exit_code)
    """
    output_dir = Path(results_file_a).parent
    verdict = status_verdict(output_dir, test_name, informational=not thresholds)
    try:
        time_a, signal_a = load_history(results_file_a, f"{label_a} result")
        time_b, signal_b = load_history(results_file_b, f"{label_b} result")
        t, a, b = align_window(time_a, signal_a, time_b, signal_b, window(time_a),
                               f"{label_a} vs {label_b}")
    except ComparisonInputError as e:
        verdict.fail(str(e))
        return math.nan, math.nan, verdict.finish()

    l2, linf = compute_norms(a, b)
    if thresholds:
        l2_max, linf_max = thresholds
        verdict.compare("l2_norm", l2, max_value=l2_max)
        verdict.compare("linf_norm", linf, max_value=linf_max)
    else:
        verdict.info("l2_norm", l2)
        verdict.info("linf_norm", linf)
    print(f"  {test_name}: L2={l2:.2e}, Linf={linf:.2e}")
    code = verdict.finish()

    plot_path = output_dir / "plots" / "comparison.png"
    shown = (time_a, signal_a, signal_b) if same_samples(time_a, time_b) else (t, a, b)
    draw_plots(lambda: plot_comparison(*shown,
                                       label_a=label_a, label_b=label_b,
                                       title=f"{test_name}: {label_a} vs {label_b}",
                                       y_label=y_label, output_path=str(plot_path),
                                       skip_time=skip_time))
    return l2, linf, code


def same_samples(t_a, t_b):
    """True if two records have the same sample times (for plotting whole records together)."""
    return len(t_a) == len(t_b) and bool(np.array_equal(t_a, t_b))
