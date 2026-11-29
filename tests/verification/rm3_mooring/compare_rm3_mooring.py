#!/usr/bin/env python3
"""
RM3 Mooring Verification Test -- compare SEA-Stack/MoorDyn results against
WEC-Sim/MoorDyn co-simulation reference data.

Required inputs (a missing one is a FAIL): the WEC-Sim body-motion, fairlead
tension and wave-elevation references, the SEA-Stack result and its _eta
file, and the MoorDyn output lines_rm3.out (or lines.out).

Comparison window: RAMP_SKIP_TIME to the end of the run, capped at the end of
the WEC-Sim records (REFERENCE_END). The generator (test_rm3_mooring.cpp:54,
63, 136-143) steps dt = 0.01 s while t <= GetSimDuration(180, 400) and
records each step, so the record ends within one step after the configured
duration. Both histories must cover the window and are interpolated linearly
onto a uniform grid with the larger of the two sample intervals spanning it
(see resample_on_window for why this does not use align_window). The wave
elevation is a diagnostic: its metrics must be finite, but its limits do not
decide the status.

Usage (called automatically by CTest):
    python compare_rm3_mooring.py <reference_dir> <results_file>

    reference_dir:  data/verification/rm3_mooring/normalized/
    results_file:   results/tests/rm3_mooring/results_rm3_mooring.txt
"""

import math
import sys
import os
from pathlib import Path

sys.path.append(os.path.join(os.path.dirname(__file__), '../../regression/utilities'))
from compare_template import create_comparison_plot

import numpy as np

from comparison_verdict import (ComparisonInputError, Verdict, align_window, history, require_coverage,
                                require_file, sim_duration)
from plot_helpers import clip_to_common_time, compute_error_metrics

sys.path.append(os.path.join(os.path.dirname(__file__), '../utilities'))
from multi_source_plot import plot_multi_source_overlay

sys.path.append(os.path.join(os.path.dirname(__file__), '../../../data/verification'))
from normalize_utils import load_and_normalize


# Two-tier cross-code tolerances: PASS (tight) / WARN (loose) / FAIL (beyond loose).
BODY_MOTION_TOL_PASS  = (1e-3, 0.15)     # (L2, L-inf) for body heave [m]
BODY_MOTION_TOL_WARN  = (5e-3, 0.5)
FAIRLEAD_TOL_PASS     = (5e+1, 5e+3)     # (L2, L-inf) for fairlead tension [N]
FAIRLEAD_TOL_WARN     = (2e+2, 2e+4)
ETA_TOL_PASS          = (1e-3, 0.05)     # (L2, L-inf) for wave elevation [m]
ETA_TOL_WARN          = (5e-3, 0.20)

RAMP_SKIP_TIME = 40.0
TIME_STEP = 0.01        # s, test_rm3_mooring.cpp:54
REFERENCE_END = 400.0   # s, end of the WEC-Sim/MoorDyn reference records
ETA_RMS_WINDOWS = [(40, 50, "post-ramp"), (140, 170, "late")]  # s


def load_reference_file(ref_dir, name, what):
    """Time and value columns of one normalized WEC-Sim/MoorDyn reference file."""
    path = require_file(Path(ref_dir) / name, what)
    t, cols, meta = load_and_normalize(path)
    if not meta['units'].startswith('s,'):
        raise ComparisonInputError(f"{what}: unexpected units in {path}")
    t, cols = history(t, cols, what)
    return np.column_stack([t, cols])


def load_moordyn_lines_out(search_dirs):
    """Try to load MoorDyn's fairlead tension output from multiple candidate locations.

    MoorDyn writes output next to its input file with the same basename
    (e.g., lines_rm3.out for lines_rm3.txt).
    """
    patterns = ["lines_rm3.out", "lines.out"]
    for d in search_dirs:
        for name in patterns:
            for candidate in [d / name,
                              d / "Mooring" / name,
                              d / "mooring" / name]:
                if candidate.exists():
                    print(f"  Found MoorDyn output: {candidate}")
                    return np.loadtxt(str(candidate), skiprows=1, ndmin=2)
    raise ComparisonInputError("MoorDyn output lines_rm3.out / lines.out not found in "
                               + ", ".join(str(d) for d in search_dirs))


def load_result(path, what, n_columns):
    require_file(path, what)
    try:
        data = np.loadtxt(path, skiprows=1, ndmin=2)
    except ValueError as e:
        raise ComparisonInputError(f"{what}: cannot read {path} ({e})") from e
    if data.shape[1] < n_columns:
        raise ComparisonInputError(f"{what}: expected {n_columns} columns in {path}")
    return data


def deduplicate_time(time, signal):
    """Remove duplicate time entries, keeping the first value for each time."""
    _, unique_idx = np.unique(time, return_index=True)
    return time[unique_idx], signal[unique_idx]


def comparison_window(test_time, what):
    """[RAMP_SKIP_TIME, end of run], capped at REFERENCE_END. The record must
    cover [RAMP_SKIP_TIME, configured duration] and end within one step after it."""
    duration = sim_duration(180.0, 400.0)  # test_rm3_mooring.cpp:63
    require_coverage(test_time, (RAMP_SKIP_TIME, duration), what)
    end = float(test_time[-1])
    if end > duration + TIME_STEP * (1.0 + 1e-6):
        raise ComparisonInputError(f"{what}: the record ends at {end:g} s, more than one step after "
                                   f"the configured duration {duration:g} s")
    return (RAMP_SKIP_TIME, min(end, REFERENCE_END))


def resample_on_window(ref_time, ref_signal, test_time, test_signal, window, what):
    """Both signals on a uniform grid spanning the declared window, with the
    larger of the two first sample intervals; each history must cover it.

    The grid points coincide with the 0.01 s samples of both records only to
    rounding (about 1e-13 s), so both records are interpolated onto the grid
    (align_window with grid=) rather than taken sample by sample.
    """
    t_start, t_end = window
    dt      = max(ref_time[1] - ref_time[0], test_time[1] - test_time[0])
    n_pts   = int(np.round((t_end - t_start) / dt)) + 1
    t_common = np.linspace(t_start, t_end, n_pts)
    t_common, ref_interp, test_interp = align_window(ref_time, ref_signal, test_time, test_signal, window,
                                                     what, grid=t_common)
    print(f"Resampled to common grid [{t_start:.2f}, {t_end:.2f}]s  "
          f"(dt={dt:.4f}, {n_pts} pts)")
    return t_common, ref_interp, test_interp


def compare_signal(ref_time, ref_signal, test_time, test_signal, label, window_of):
    """Error norms of one time-series signal over the declared window.

    Returns (l2, linf, ref_data, test_data): the norms, computed as the
    regression plot template computes them, and the resampled (time, value)
    arrays they refer to.
    """
    ref_time, ref_signal   = deduplicate_time(ref_time, ref_signal)
    test_time, test_signal = deduplicate_time(test_time, test_signal)
    ref_time, ref_signal = history(ref_time, ref_signal, f"{label} (WEC-Sim)")
    test_time, test_signal = history(test_time, test_signal, f"{label} (SEA-Stack)")

    t_common, ref_interp, test_interp = resample_on_window(
        ref_time, ref_signal, test_time, test_signal, window_of(test_time), label)

    ref_data  = np.column_stack([t_common, ref_interp])
    test_data = np.column_stack([t_common, test_interp])
    n1, n2, _, _ = compute_error_metrics(*clip_to_common_time(ref_data, test_data))
    return n1, n2, ref_data, test_data


def chain_status(n1, n2, tol_pass, tol_warn):
    if n1 <= tol_pass[0] and n2 <= tol_pass[1]:
        return "PASS"
    if n1 <= tol_warn[0] and n2 <= tol_warn[1]:
        return "WARN"
    return "FAIL"


def main():
    if len(sys.argv) != 3:
        print("Usage: compare_rm3_mooring.py <reference_dir> <results_file>")
        sys.exit(1)

    ref_dir      = Path(sys.argv[1])
    results_file = Path(sys.argv[2])

    print(f"Reference dir: {ref_dir}")
    print(f"Results file:  {results_file}")

    verdict = Verdict("rm3_mooring", results_file.parent / "rm3_mooring.status.json")
    plots = []  # (label, units, ref_data, test_data, ref file label, test file label, report_ready)

    def gated(label, key, tol_pass, tol_warn, units, ref_label, test_label, report_ready, *signals):
        """Compare one signal; record the PASS / WARN / FAIL chain of its two norms."""
        try:
            n1, n2, ref_data, test_data = compare_signal(*signals, label, lambda t: comparison_window(t, label))
        except ComparisonInputError as e:
            verdict.fail(str(e))
            return
        # PASS within the tight limits, WARN within the loose ones, FAIL beyond.
        verdict.compare(f"{key}.l2_norm", n1, max_value=tol_warn[0], warn_max=tol_pass[0], record=False)
        verdict.compare(f"{key}.linf_norm", n2, max_value=tol_warn[1], warn_max=tol_pass[1], record=False)
        verdict.metrics[key] = {"l2_norm": n1, "linf_norm": n2}
        print(f"  {label}: L2={n1:.2e} (pass {tol_pass[0]:.0e} / warn {tol_warn[0]:.0e}), "
              f"Linf={n2:.2e} (pass {tol_pass[1]:.0e} / warn {tol_warn[1]:.0e}) -> "
              f"{chain_status(n1, n2, tol_pass, tol_warn)}")
        plots.append((label, units, ref_data, test_data, ref_label, test_label, report_ready))

    # ── Inputs ───────────────────────────────────────────────────────────
    try:
        ref_body = load_reference_file(ref_dir, "wecsim_moordyn_body_motions.txt", "WEC-Sim body motions")
        ref_tension = load_reference_file(ref_dir, "wecsim_moordyn_fairlead_tensions.txt",
                                          "WEC-Sim fairlead tensions")
        ref_eta = load_reference_file(ref_dir, "wecsim_moordyn_wave_elevation.txt", "WEC-Sim wave elevation")
        ss_data = load_result(results_file, "SEA-Stack result", 3)
        ss_eta_file = results_file.parent / (results_file.stem + "_eta.txt")
        ss_eta = load_result(ss_eta_file, "SEA-Stack wave elevation", 2)
        # MoorDyn writes output next to its input file. Search several likely locations.
        build_dir = Path(os.environ.get("SEASTACK_BUILD_DIR", ""))
        moordyn_data_dir = build_dir / "data" / "demos" / "rm3" / "mooring" if build_dir.is_dir() else Path()
        search_dirs = [
            moordyn_data_dir,
            results_file.parent,
            results_file.parent.parent.parent,
            Path.cwd(),
        ]
        ss_tension = load_moordyn_lines_out(search_dirs)
        if ss_tension.shape[1] < 4:
            raise ComparisonInputError("MoorDyn output has fewer than 4 columns")
    except ComparisonInputError as e:
        verdict.fail(str(e))
        sys.exit(verdict.finish())

    # ── Body motions ─────────────────────────────────────────────────────
    print("\n--- Body motion comparison (SEA-Stack vs WEC-Sim) ---")
    for col_idx, label, rpt_ready in [(1, "Float Heave Z", True),
                                       (2, "Plate Heave Z", False)]:
        gated(label, label.lower().replace(" ", "_"), BODY_MOTION_TOL_PASS, BODY_MOTION_TOL_WARN, "m",
              f"wecsim_moordyn_body_motions.txt col {col_idx}", str(results_file.name), rpt_ready,
              ref_body[:, 0], ref_body[:, col_idx], ss_data[:, 0], ss_data[:, col_idx])

    # ── Fairlead tensions (MoorDyn lines.out) ────────────────────────────
    print("\n--- Fairlead tension comparison (SEA-Stack/MoorDyn vs WEC-Sim/MoorDyn) ---")
    for col_idx, label, rpt_ready in [(1, "FairTen4", True),
                                       (2, "FairTen5", False),
                                       (3, "FairTen6", False)]:
        gated(label, label.lower(), FAIRLEAD_TOL_PASS, FAIRLEAD_TOL_WARN, "N",
              f"wecsim_moordyn_fairlead_tensions.txt col {col_idx}", "lines.out", rpt_ready,
              ref_tension[:, 0], ref_tension[:, col_idx], ss_tension[:, 0], ss_tension[:, col_idx])

    # ── Wave elevation diagnostic (finite metrics required, limits not gating) ─
    print("\n--- Wave elevation diagnostic (SEA-Stack reconstructed vs WEC-Sim) ---")
    eta_status = None
    try:
        eta_l2, eta_linf, eta_ref_data, eta_test_data = compare_signal(
            ref_eta[:, 0], ref_eta[:, 1], ss_eta[:, 0], ss_eta[:, 1], "Wave Elevation",
            lambda t: comparison_window(t, "Wave Elevation"))
        if not (math.isfinite(eta_l2) and math.isfinite(eta_linf)):
            raise ComparisonInputError(f"wave elevation norms are not finite ({eta_l2}, {eta_linf})")
        eta_status = chain_status(eta_l2, eta_linf, ETA_TOL_PASS, ETA_TOL_WARN)
        print(f"  Wave Elevation: L2={eta_l2:.2e}, Linf={eta_linf:.2e} -> {eta_status} (diagnostic)")
        verdict.metrics["wave_elevation"] = {"l2_norm": eta_l2, "linf_norm": eta_linf}
        plots.append(("Wave Elevation", "m", eta_ref_data, eta_test_data, "wecsim_moordyn_wave_elevation.txt",
                      ss_eta_file.name, False))

        # Amplitude envelope diagnostic: compare RMS in two declared time windows
        for t_lo, t_hi, label in ETA_RMS_WINDOWS:
            require_coverage(ref_eta[:, 0], (t_lo, t_hi), f"WEC-Sim wave elevation, {label} window")
            require_coverage(ss_eta[:, 0], (t_lo, t_hi), f"SEA-Stack wave elevation, {label} window")
            ref_mask = (ref_eta[:, 0] >= t_lo) & (ref_eta[:, 0] <= t_hi)
            ss_mask = (ss_eta[:, 0] >= t_lo) & (ss_eta[:, 0] <= t_hi)
            ref_rms = np.std(ref_eta[ref_mask, 1])
            ss_rms = np.std(ss_eta[ss_mask, 1])
            ratio = ss_rms / ref_rms if ref_rms > 1e-10 else float('nan')
            print(f"  Eta RMS [{t_lo}-{t_hi}s] ({label}): "
                  f"ref={ref_rms:.4f} m, SS={ss_rms:.4f} m, ratio={ratio:.2f}")
            verdict.info(f"eta_rms_ratio_{label}", float(ratio))
    except ComparisonInputError as e:
        verdict.fail(str(e))

    # ── Diagnostic summary ────────────────────────────────────────────────
    print("\n" + "=" * 50)
    print("  RM3 MOORING DIAGNOSTIC SUMMARY")
    print("=" * 50)
    for key, label in [("wave_elevation", "Wave elevation"),
                       ("float_heave_z", "Float heave"),
                       ("plate_heave_z", "Plate heave"),
                       ("fairten4", "FairTen4"),
                       ("fairten5", "FairTen5"),
                       ("fairten6", "FairTen6")]:
        m = verdict.metrics.get(key)
        if m:
            print(f"  {label:20s}  L2={m['l2_norm']:.2e}  Linf={m['linf_norm']:.2e}")
    print()
    print("  Interpretation:")
    if eta_status == "FAIL":
        print("    -> Wave elevation FAIL: possible depth, phase, or interpolation mismatch")
        print("    -> All downstream errors (motions, tensions) may be consequences of wave mismatch")
    elif eta_status in ("PASS", "WARN"):
        if verdict.status == "FAIL":
            print("    -> Waves match but motions/tensions FAIL: hydrodynamic or mooring differences")
        else:
            print("    -> All signals within tolerance")
    else:
        print("    -> Wave elevation not compared")
    print("=" * 50)

    # ── Status, then plots ───────────────────────────────────────────────
    if eta_status == "FAIL":
        verdict.note("Wave elevation mismatch; downstream errors may be consequences")
    code = verdict.finish()

    try:
        plots_dir = results_file.parent / "plots"
        plots_dir.mkdir(parents=True, exist_ok=True)
        for stale in plots_dir.glob("*.png"):
            stale.unlink()
        for label, units, ref_data, test_data, ref_label, test_label, report_ready in plots:
            # report_ready False: '_overlay' suffix, excluded from the verification report
            create_comparison_plot(
                ref_data, test_data,
                test_name=f"RM3 Mooring Verification - {label}",
                output_dir=str(plots_dir),
                ref_file_path=ref_label,
                test_file_path=test_label,
                y_label=f"{label} ({units})",
                output_suffix='comparison' if report_ready else 'overlay',
                ref_label="WEC-Sim",
            )
        if eta_status is not None:
            plot_multi_source_overlay(
                {
                    'SEA-Stack': (ss_eta[:, 0], ss_eta[:, 1]),
                    'WEC-Sim (reference)': (ref_eta[:, 0], ref_eta[:, 1]),
                },
                title="RM3 Mooring -- Wave Elevation",
                y_label="Elevation (m)",
                output_path=str(plots_dir / "rm3_mooring_wave_elevation_overlay.png"),
                baseline_key="WEC-Sim (reference)",
                time_range=(RAMP_SKIP_TIME, None),
            )
    except Exception as e:
        print(f"  Warning: plots not drawn ({e}); the verdict above stands")

    print(f"\n=== RM3 MOORING VERIFICATION: {verdict.status} ===")
    sys.exit(code)


if __name__ == "__main__":
    main()
