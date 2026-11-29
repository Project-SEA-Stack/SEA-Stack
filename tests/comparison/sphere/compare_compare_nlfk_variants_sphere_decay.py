#!/usr/bin/env python3
"""
C7 (docs/theory/NONLINEAR_FROUDE_KRYLOV.md, section 9): still-water decay of
the IEA sphere from 1 m and 5 m with the three nonlinear variants.

Pass criteria:
  - NL FK Airy + Wheeler and NL FK long-wave heave are bit-identical (in still
    water both take the same code path);
  - NL FK vs calm-water nonlinear hydrostatics: max |heave difference|
    <= MAX_DIFF_M (surface pressure integral vs divergence-theorem volume
    differ only by round-off).

Comparison window: the whole run, 0 to HeaveCase::t_end = 40 s
(test_compare_nlfk_variants_sphere_decay.cpp:34; nlfk_sphere_heave.h:148-153
writes t = 0 and then every step while t < t_end - dt/2).
"""

import sys
from pathlib import Path

sys.path.append(str(Path(__file__).parent.parent / "utilities"))
from compare_template_internal import draw_plots, load_history, plot_comparison, status_verdict
from comparison_verdict import ComparisonInputError, align_window

import numpy as np

TEST_NAME = "compare_nlfk_variants_sphere_decay"
MAX_DIFF_M = 1e-6
CASES = ["decay_1m", "decay_5m"]
WINDOW = (0.0, 40.0)  # s, test_compare_nlfk_variants_sphere_decay.cpp:34


def main():
    if len(sys.argv) != 2:
        print(f"Usage: {Path(__file__).name} <results_base_path>")
        sys.exit(1)
    base_dir = Path(sys.argv[1])
    verdict = status_verdict(base_dir, TEST_NAME)
    case_plots = []
    lines = ["| Case | Airy vs long-wave | Max abs(NL FK - NL hydrostatics) (m) | Heave range (m) |",
             "|---|---|---|---|"]
    for case in CASES:
        paths = {m: base_dir / f"{case}_{m}_heave.txt"
                 for m in ("nl_hydrostatics", "nlfk_airy_wheeler", "nlfk_hydrostatic")}
        try:
            data = {m: load_history(p, f"{case} {m} heave") for m, p in paths.items()}
            t_hs, z_hs = data["nl_hydrostatics"]
            t_aw, z_aw = data["nlfk_airy_wheeler"]
            _, hs_w, aw_w = align_window(t_hs, z_hs, t_aw, z_aw, WINDOW,
                                         f"{case}: NL FK (Airy + Wheeler) vs NL hydrostatics")
            # Long-wave coverage of the same window; bit identity is checked on the file text.
            align_window(t_hs, z_hs, *data["nlfk_hydrostatic"], WINDOW, f"{case}: NL FK (long-wave)")
        except ComparisonInputError as e:
            verdict.fail(str(e))
            continue
        identical = (paths["nlfk_airy_wheeler"].read_text(encoding="utf-8").splitlines()[5:]
                     == paths["nlfk_hydrostatic"].read_text(encoding="utf-8").splitlines()[5:])
        diff = float(np.max(np.abs(aw_w - hs_w)))
        verdict.compare(f"{case}_nlfk_vs_nl_hydrostatics_max_diff_m", diff, max_value=MAX_DIFF_M)
        verdict.info(f"{case}_airy_vs_long_wave_identical", identical)
        verdict.require(identical, f"{case}: NL FK Airy and long-wave runs are bit-identical")
        lines.append(f"| {case} | {'identical' if identical else 'DIFFERENT'} | {diff:.2e} | "
                     f"[{z_hs.min():+.3f}, {z_hs.max():+.3f}] |")
        case_plots.append((case, t_hs, z_hs, z_aw, identical))

    summary = "\n".join(lines)
    print(summary)
    (base_dir / "summary.md").write_text(summary + "\n", encoding="utf-8")
    code = verdict.finish()

    def plots():
        for case, t_hs, z_hs, z_aw, identical in case_plots:
            plot_comparison(
                t_hs, z_hs, z_aw,
                label_a="NL hydrostatics (calm water)",
                label_b="NL FK (Airy + Wheeler)",
                title=(f"C7: Decay from {case.split('_')[1][:-1]} m, NL FK vs NL Hydrostatics "
                       f"(Long-Wave {'Identical' if identical else 'DIFFERENT'})"),
                y_label="Heave (m)",
                output_path=str(base_dir / "plots" / f"c7_{case}_heave.png"),
                test_name_full=TEST_NAME,
            )

    draw_plots(plots)
    sys.exit(code)


if __name__ == "__main__":
    main()
