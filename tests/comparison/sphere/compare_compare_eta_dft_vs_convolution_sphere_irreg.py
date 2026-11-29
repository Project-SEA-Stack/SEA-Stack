#!/usr/bin/env python3
"""
Comparison script: DFT-based eta-import vs direct eta convolution
on the sphere irregular wave case.

Compares:
  1. Eta reconstruction (primary): DFT eta vs convolution eta (original)
  2. Body response (secondary): DFT heave vs convolution heave

This is a non-gating (WARN) comparison.  Thresholds are documented
as engineering guidelines; exceeding one gives WARN, not FAIL. Missing or
invalid results, and non-finite metrics, are a FAIL.

Comparison window: SKIP_TIME to the end of the run. The generator
(test_compare_eta_dft_vs_convolution_sphere_irreg.cpp:39, 133, 194, 253)
steps kDt = 0.015 s while t <= GetSimDuration(300, 600) and records each step.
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

import numpy as np

SKIP_TIME = 60.0
TIME_STEP = 0.015  # s, kDt in test_compare_eta_dft_vs_convolution_sphere_irreg.cpp:39
TEST_NAME = "compare_eta_dft_vs_convolution_sphere_irreg"

# Engineering guideline thresholds (non-gating).
# With the Fourier-frequency DFT fix, eta reconstruction is nearly exact
# (limited only by band-pass truncation), so these can be tight.
ETA_L2_GUIDELINE   = 0.01   # m
ETA_LINF_GUIDELINE = 0.10   # m
ETA_RMS_RATIO_MIN  = 0.95   # late/early ratio
HEAVE_L2_GUIDELINE   = 0.05  # m
HEAVE_LINF_GUIDELINE = 0.25  # m


def rms_in_window(time, signal, t_lo, t_hi):
    mask = (time >= t_lo) & (time <= t_hi)
    if not mask.any():
        return float('nan')
    return float(np.std(signal[mask]))


def main():
    if len(sys.argv) != 2:
        print(f"Usage: {Path(__file__).name} <results_base_path>")
        sys.exit(1)

    base_dir = Path(sys.argv[1])
    conv_eta_file  = base_dir / "convolution_eta.txt"
    dft_eta_file   = base_dir / "dft_eta.txt"
    conv_heave_file = base_dir / "convolution.txt"
    dft_heave_file  = base_dir / "dft.txt"

    output_dir = base_dir
    duration = sim_duration(300.0, 600.0)  # test_compare_eta_dft_vs_convolution_sphere_irreg.cpp:253
    # Guideline checks: WARN above a guideline, never FAIL on a finite value.
    verdict = status_verdict(output_dir, TEST_NAME, informational=True)
    try:
        # ── 1. Eta reconstruction comparison (primary) ───────────────────
        print("\n--- Eta reconstruction: convolution vs DFT ---")
        t_conv_eta, conv_eta = load_history(conv_eta_file, "convolution eta")
        t_dft_eta, dft_eta = load_history(dft_eta_file, "DFT eta")
        window = step_loop_window(t_conv_eta, SKIP_TIME, duration, TIME_STEP, "convolution eta")
        t_eta, conv_eta_w, dft_eta_w = align_window(t_conv_eta, conv_eta, t_dft_eta, dft_eta, window,
                                                    "eta: convolution vs DFT")

        eta_l2, eta_linf = compute_norms(conv_eta_w, dft_eta_w)
        verdict.compare("eta_l2", eta_l2, warn_max=ETA_L2_GUIDELINE)
        verdict.compare("eta_linf", eta_linf, warn_max=ETA_LINF_GUIDELINE)
        print(f"  Eta: L2={eta_l2:.2e} (guideline {ETA_L2_GUIDELINE}), "
              f"Linf={eta_linf:.2e} (guideline {ETA_LINF_GUIDELINE})")

        # RMS ratio: detect amplitude decay over time. The late window ends at
        # the last compared sample (the end of the declared window).
        t_max = t_eta[-1]
        early_lo, early_hi = SKIP_TIME, min(SKIP_TIME + 60.0, t_max)
        late_lo, late_hi   = max(t_max - 60.0, SKIP_TIME + 60.0), t_max

        rms_early = rms_in_window(t_dft_eta, dft_eta, early_lo, early_hi)
        rms_late  = rms_in_window(t_dft_eta, dft_eta, late_lo, late_hi)
        rms_ratio = rms_late / rms_early if rms_early > 1e-10 else float('nan')
        verdict.compare("eta_rms_ratio_late_over_early", rms_ratio, warn_min=ETA_RMS_RATIO_MIN)
        print(f"  Eta RMS ratio (late/early): {rms_ratio:.3f} "
              f"(guideline > {ETA_RMS_RATIO_MIN})")

        # ── 2. Body response comparison (secondary) ─────────────────────
        print("\n--- Heave response: convolution vs DFT ---")
        t_conv_h, conv_h = load_history(conv_heave_file, "convolution heave")
        t_dft_h, dft_h = load_history(dft_heave_file, "DFT heave")
        window_h = step_loop_window(t_conv_h, SKIP_TIME, duration, TIME_STEP, "convolution heave")
        _, conv_h_w, dft_h_w = align_window(t_conv_h, conv_h, t_dft_h, dft_h, window_h,
                                            "heave: convolution vs DFT")

        heave_l2, heave_linf = compute_norms(conv_h_w, dft_h_w)
        verdict.compare("heave_l2", heave_l2, warn_max=HEAVE_L2_GUIDELINE)
        verdict.compare("heave_linf", heave_linf, warn_max=HEAVE_LINF_GUIDELINE)
        print(f"  Heave: L2={heave_l2:.2e} (guideline {HEAVE_L2_GUIDELINE}), "
              f"Linf={heave_linf:.2e} (guideline {HEAVE_LINF_GUIDELINE})")
    except ComparisonInputError as e:
        verdict.fail(str(e))
        sys.exit(verdict.finish())

    # ── Status (non-gating), then plots ──────────────────────────────
    code = verdict.finish()

    def plots():
        plot_comparison(
            t_conv_eta, conv_eta, dft_eta,
            label_a="Convolution (original)", label_b="DFT (reconstructed)",
            title=f"{TEST_NAME}: Eta",
            y_label="Elevation (m)",
            output_path=str(output_dir / "plots" / "eta.png"),
            skip_time=SKIP_TIME,
        )
        plot_comparison(
            t_conv_h, conv_h, dft_h,
            label_a="Convolution", label_b="DFT",
            title=f"{TEST_NAME}: Heave",
            y_label="Heave (m)",
            output_path=str(output_dir / "plots" / "heave.png"),
            skip_time=SKIP_TIME,
        )

    draw_plots(plots)
    sys.exit(code)


if __name__ == '__main__':
    main()
