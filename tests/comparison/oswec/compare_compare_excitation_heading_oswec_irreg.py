#!/usr/bin/env python3
"""
Comparison script: IRF-convolution vs frequency-domain excitation for an
oblique (30 deg) long-crested sea on the OSWEC.

Pass/fail, using normalised RMS differences of flap pitch after the ramp:
  - IRF 30 deg vs FD 30 deg must agree (0.4 % on Windows, Nov 2026).
  - IRF on a tabulated elevation record with direction 30 deg (the eta_file
    path) vs IRF on the 30 deg component sea must agree (2e-8 on Windows,
    Nov 2026; the record holds the same elevation at the origin).
  - IRF 30 deg vs IRF 0 deg must differ (the heading must not be ignored;
    before the fix the two were bit-identical).

Comparison window: SKIP_TIME to the end of the run. The generator
(test_compare_excitation_heading_oswec_irreg.cpp:57-58, 138-141) steps
dt = 0.015 s while t <= GetSimDuration(200, 400) and records each step.
"""

import sys
from pathlib import Path

sys.path.append(str(Path(__file__).parent.parent / "utilities"))
from compare_template_internal import (
    draw_plots,
    load_history,
    np,
    plot_comparison,
    status_verdict,
    step_loop_window,
)
from comparison_verdict import ComparisonInputError, align_window, sim_duration

SKIP_TIME = 60.0          # s, after the 30 s ramp has settled
TIME_STEP = 0.015         # s, test_compare_excitation_heading_oswec_irreg.cpp:57
MAX_IRF_VS_FD = 0.02      # normalised RMS, IRF 30 deg vs FD 30 deg
MAX_ETA_VS_IRF = 0.01     # normalised RMS, eta-record IRF 30 deg vs IRF 30 deg
MIN_30_VS_0 = 0.05        # normalised RMS, IRF 30 deg vs IRF 0 deg

TEST_NAME = "compare_excitation_heading_oswec_irreg"


def nrms(a, b):
    """RMS of a - b over the RMS of b, on the same samples."""
    diff = a - b
    return float(np.sqrt(np.mean(diff ** 2)) / np.sqrt(np.mean(b ** 2)))


def main():
    if len(sys.argv) != 2:
        print(f"Usage: {Path(__file__).name} <results_base_path>")
        sys.exit(1)

    base_dir = Path(sys.argv[1])
    duration = sim_duration(200.0, 400.0)  # test_compare_excitation_heading_oswec_irreg.cpp:58
    verdict = status_verdict(base_dir, TEST_NAME)
    names = ("irf_0", "irf_30", "fd_30", "eta_irf_30")
    try:
        runs = {name: load_history(base_dir / f"{name}.txt", f"{name} pitch") for name in names}
        window = step_loop_window(runs["irf_0"][0], SKIP_TIME, duration, TIME_STEP, "irf_0 pitch")

        def pair(test, ref):
            """(test, ref) on the samples of ref in the window."""
            _, r, s = align_window(*runs[ref], *runs[test], window, f"{test} vs {ref}")
            return s, r

        irf_vs_fd = nrms(*pair("irf_30", "fd_30"))
        eta_vs_irf = nrms(*pair("eta_irf_30", "irf_30"))
        d30_vs_d0 = nrms(*pair("irf_30", "irf_0"))
    except ComparisonInputError as e:
        verdict.fail(str(e))
        sys.exit(verdict.finish())

    verdict.compare("nrms_irf30_vs_fd30", irf_vs_fd, max_value=MAX_IRF_VS_FD)
    verdict.compare("nrms_eta_irf30_vs_irf30", eta_vs_irf, max_value=MAX_ETA_VS_IRF)
    verdict.compare("nrms_irf30_vs_irf0", d30_vs_d0, min_value=MIN_30_VS_0)
    verdict.info("max_nrms_irf30_vs_fd30", MAX_IRF_VS_FD)
    verdict.info("max_nrms_eta_irf30_vs_irf30", MAX_ETA_VS_IRF)
    verdict.info("min_nrms_irf30_vs_irf0", MIN_30_VS_0)

    print(f"  IRF 30 vs FD 30         : normalised RMS = {irf_vs_fd:.4f} (max {MAX_IRF_VS_FD})")
    print(f"  eta IRF 30 vs IRF 30    : normalised RMS = {eta_vs_irf:.4f} (max {MAX_ETA_VS_IRF})")
    print(f"  IRF 30 vs IRF 0         : normalised RMS = {d30_vs_d0:.4f} (min {MIN_30_VS_0})")
    code = verdict.finish()

    def plots():
        t, fd_30 = runs["fd_30"]
        _, irf_30 = runs["irf_30"]
        _, eta_30 = runs["eta_irf_30"]
        plot_comparison(t, fd_30, irf_30, label_a="FD 30 deg", label_b="IRF 30 deg",
                        title=f"{TEST_NAME}: FD vs IRF at 30 deg", y_label="Flap pitch (deg)",
                        output_path=str(base_dir / "plots" / "comparison.png"), skip_time=SKIP_TIME)
        plot_comparison(t, irf_30, eta_30, label_a="IRF 30 deg (components)", label_b="IRF 30 deg (eta record)",
                        title=f"{TEST_NAME}: eta record vs components at 30 deg", y_label="Flap pitch (deg)",
                        output_path=str(base_dir / "plots" / "comparison_eta.png"), skip_time=SKIP_TIME)

    draw_plots(plots)
    sys.exit(code)


if __name__ == "__main__":
    main()
