#!/usr/bin/env python3
"""
C5 (docs/theory/NONLINEAR_FROUDE_KRYLOV.md, section 9): RM3 at steepness
0.0005, float with NL FK (plate linear) vs all linear.

Steady heave of float and plate is fitted on [cos wt, sin wt, 1] over the last
N_FIT_PERIODS periods. Pass: for both bodies at every frequency, amplitude
within AMP_TOL_PCT and phase within PHASE_TOL_DEG of the all-linear run.

Fit window: the last N_FIT_PERIODS periods before the configured end
Duration(w) = kRampDuration + max(30 T, 400 s)
(test_compare_nlfk_float_rm3_reg.cpp:49-50, 54, 137-138; the loop stops at
t < end - dt/2, so the last sample is within one step of the end).
"""

import sys
from pathlib import Path

sys.path.append(str(Path(__file__).parent.parent / "utilities"))
sys.path.append(str(Path(__file__).parent.parent.parent / "verification" / "utilities"))
from compare_template_internal import draw_plots, load_history, require_fit_window, status_verdict
from comparison_verdict import ComparisonInputError
from verification_plot import create_verification_rao_plot

import numpy as np

TEST_NAME = "compare_nlfk_float_rm3_reg"
N_FIT_PERIODS = 10
AMP_TOL_PCT = 1.0
PHASE_TOL_DEG = 1.0
BODIES = ["float", "plate"]
N_FREQUENCIES = 9  # w = 0.4 to 1.2 rad/s, see test_compare_nlfk_float_rm3_reg.cpp
# Frequency tags the generator writes, "w%.1f" with '.' -> 'p' (test_compare_nlfk_float_rm3_reg.cpp:158-165).
FREQUENCY_TAGS = [f"w{w // 10}p{w % 10}" for w in range(4, 13)]
TIME_STEP = 0.01      # s, test_compare_nlfk_float_rm3_reg.cpp:49
RAMP_DURATION = 20.0  # s, test_compare_nlfk_float_rm3_reg.cpp:50


def run_duration(w):
    """Duration(omega) in test_compare_nlfk_float_rm3_reg.cpp:54 [s]."""
    return RAMP_DURATION + max(30.0 * 2.0 * np.pi / w, 400.0)


def read_header_value(path, key):
    with open(path, encoding="utf-8") as f:
        for line in f:
            parts = line.lstrip("#").split()
            if line.startswith("#") and len(parts) == 2 and parts[0] == key:
                return float(parts[1])
    raise ComparisonInputError(f"{key} not found in {path}")


def fit(path):
    t, cols = load_history(path, path.name, columns=(1, 2))
    w = read_header_value(path, "omega_rad_s")
    require_fit_window(t, run_duration(w), N_FIT_PERIODS, w, TIME_STEP, path.name)
    d = np.column_stack([t, cols])
    sel = t >= t[-1] - N_FIT_PERIODS * 2.0 * np.pi / w
    m = np.column_stack([np.cos(w * t[sel]), np.sin(w * t[sel]), np.ones(sel.sum())])
    out = []
    for col in (1, 2):
        c, *_ = np.linalg.lstsq(m, d[sel, col], rcond=None)
        out.append(c[0] - 1j * c[1])
    return w, out


def main():
    if len(sys.argv) != 2:
        print(f"Usage: {Path(__file__).name} <results_base_path>")
        sys.exit(1)
    base_dir = Path(sys.argv[1])
    verdict = status_verdict(base_dir, TEST_NAME)
    lines = ["| w (rad/s) | Body | Linear amp (m) | Float NL FK amp (m) | Amp diff (%) | Phase diff (deg) |",
             "|---|---|---|---|---|---|"]
    found = sorted(p.stem.split("_")[0] for p in base_dir.glob("w*_linear.txt"))
    if found != sorted(FREQUENCY_TAGS):
        verdict.fail(f"expected {N_FREQUENCIES} frequencies {FREQUENCY_TAGS}, found {found}")
    linear_files = sorted(base_dir / f"{tag}_linear.txt" for tag in FREQUENCY_TAGS)
    rao_points = {body: [] for body in BODIES}  # (omega, linear RAO, NL FK RAO)
    for lin_path in linear_files:
        nl_path = base_dir / lin_path.name.replace("_linear", "_float_nlfk")
        try:
            w, z_lin = fit(lin_path)
            _, z_nl = fit(nl_path)
            a = read_header_value(lin_path, "wave_amplitude_m")
        except ComparisonInputError as e:
            verdict.fail(str(e))
            continue
        for body, zl, zn in zip(BODIES, z_lin, z_nl):
            rao_points[body].append((w, zl / a, zn / a))
            amp_err = 100.0 * (abs(zn) / abs(zl) - 1.0)
            ph_err = float(np.degrees(np.angle(zn / zl)))
            key = f"{lin_path.stem.split('_')[0]}_{body}"
            verdict.info(f"{key}_amp_diff_pct", amp_err)
            verdict.info(f"{key}_phase_diff_deg", ph_err)
            lines.append(f"| {w:.2f} | {body} | {abs(zl):.5f} | {abs(zn):.5f} | {amp_err:+.3f} | {ph_err:+.3f} |")
            verdict.compare(f"w = {w:.2f} {body}: |amplitude difference| (%)", abs(amp_err),
                            max_value=AMP_TOL_PCT, record=False)
            verdict.compare(f"w = {w:.2f} {body}: |phase difference| (deg)", abs(ph_err),
                            max_value=PHASE_TOL_DEG, record=False)

    summary = "\n".join(lines)
    print(summary)
    (base_dir / "summary.md").write_text(summary + "\n", encoding="utf-8")
    code = verdict.finish()

    def plots():
        for body, pts in rao_points.items():
            if not pts:
                continue
            pts.sort(key=lambda p: p[0])
            w = np.array([p[0] for p in pts])
            z_lin = np.array([p[1] for p in pts])
            z_nl = np.array([p[2] for p in pts])
            create_verification_rao_plot(
                w, np.abs(z_lin), np.angle(z_lin), w, np.abs(z_nl), np.angle(z_nl),
                title=f"C5: RM3 {body.capitalize()} Heave RAO, Steepness 0.0005 — Float NL FK vs All Linear",
                amp_label=f"{body.capitalize()} heave RAO (m/m)",
                output_path=str(base_dir / "plots" / f"c5_{body}_heave_rao.png"),
                ref_label="SEA-Stack all linear",
                sim_label="SEA-Stack float NL FK (Airy + Wheeler)",
                amp_errors=np.abs(np.abs(z_nl) / np.abs(z_lin) - 1.0),
                phase_errors=np.abs(np.angle(z_nl / z_lin)),
                ref_file_path=str(base_dir),
                test_file_path=str(base_dir),
                error_thresholds=(AMP_TOL_PCT / 100.0, 2.0 * AMP_TOL_PCT / 100.0),
            )

    draw_plots(plots)
    sys.exit(code)


if __name__ == "__main__":
    main()
