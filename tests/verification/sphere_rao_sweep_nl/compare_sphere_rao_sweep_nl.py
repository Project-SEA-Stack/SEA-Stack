#!/usr/bin/env python3
"""
IEA OES Task 10 sphere at steepness S = H/(g T^2) = 0.01: SEA-Stack nonlinear
Froude-Krylov (NL FK) heave RAO vs the MARIN (aNySIM) and NREL (WEC-Sim)
weakly nonlinear results (docs/theory/NONLINEAR_FROUDE_KRYLOV.md, section 10).

Usage (called by CTest):
    python compare_sphere_rao_sweep_nl.py <normalized_dir> <results_index_file>

Pass criterion (fixed in the theory doc before any run): for the free body
and the optimum-PTO body, at every period the NL FK (Airy + Wheeler) RAO lies
within [min(MARIN, NREL) - 5% of their mean, max(MARIN, NREL) + 5% of their
mean]. Linear and long-wave NL FK RAOs are reported for information.

RAO: first-harmonic heave amplitude (least-squares fit of cos, sin and a
constant over the last N_FIT_PERIODS periods) divided by the wave amplitude.

Every result file (both configurations, PERIODS, MODELS) and every reference
table is required; a missing, empty or invalid one is a FAIL. Fit window: the
last N_FIT_PERIODS periods before the configured end
t_end = kRampDuration + kSteadyPeriods T (test_sphere_rao_sweep_nl.cpp:32-35,
66-67), with dt = 0.01 s (nlfk_sphere_heave.h:60, 149; the loop stops at
t < t_end - dt/2, so the last sample is within one step of t_end).
"""

import os
import sys
from pathlib import Path

sys.path.append(os.path.join(os.path.dirname(__file__), '..', '..', 'regression', 'utilities'))
import compare_template  # noqa: F401  (adds tests/utilities to sys.path)

sys.path.append(os.path.join(os.path.dirname(__file__), '..', 'utilities'))
from verification_plot import create_verification_rao_plot

sys.path.append(os.path.join(os.path.dirname(__file__), '..', '..', '..', 'data', 'verification'))
from normalize_utils import load_standard

import numpy as np

from comparison_verdict import ComparisonInputError, Verdict, history, require_coverage, require_file

TEST_NAME = "sphere_rao_sweep_nl"
N_FIT_PERIODS = 10
BAND_WIDENING = 0.05
CONFIGS = ["free", "pto"]
CHECKED_MODEL = "nlfk_airy_wheeler"
MODELS = ["linear", "nlfk_airy_wheeler", "nlfk_hydrostatic"]
NONLINEAR_REFS = ["marin", "nrel"]
LINEAR_REF = "inwave"
# Generator constants, test_sphere_rao_sweep_nl.cpp:32-35 and nlfk_sphere_heave.h:60.
RAMP_DURATION = 30.0   # s
STEADY_PERIODS = 25.0
PERIODS = [3.0, 4.0, 4.4, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0]  # s
TIME_STEP = 0.01       # s


def read_header(path):
    values = {}
    with open(path, encoding="utf-8") as f:
        for line in f:
            if not line.startswith("#"):
                break
            parts = line.lstrip("#").split()
            if len(parts) == 2:
                try:
                    values[parts[0]] = float(parts[1])
                except ValueError:
                    values[parts[0]] = parts[1]
    return values


def fit_rao(path, period):
    """Return (omega, RAO amplitude) from a heave time-series file of the run at `period` [s]."""
    header = read_header(require_file(path, path.name))
    for key in ("omega_rad_s", "wave_amplitude_m"):
        if not isinstance(header.get(key), float):
            raise ComparisonInputError(f"{path.name}: header has no numeric {key}")
    w, a = header["omega_rad_s"], header["wave_amplitude_m"]
    try:
        d = np.loadtxt(path, comments="#", ndmin=2)
    except ValueError as e:
        raise ComparisonInputError(f"{path.name}: cannot read ({e})") from e
    if d.shape[1] < 2:
        raise ComparisonInputError(f"{path.name}: fewer than 2 columns")
    t, z = history(d[:, 0], d[:, 1], path.name)
    end = RAMP_DURATION + STEADY_PERIODS * period  # test_sphere_rao_sweep_nl.cpp:67
    require_coverage(t, (end - N_FIT_PERIODS * 2.0 * np.pi / w, end), path.name, tolerance=TIME_STEP)
    if t[-1] > end + TIME_STEP:
        raise ComparisonInputError(f"{path.name}: the record ends at {t[-1]:g} s, after the configured {end:g} s")
    sel = t >= t[-1] - N_FIT_PERIODS * 2.0 * np.pi / w
    m = np.column_stack([np.cos(w * t[sel]), np.sin(w * t[sel]), np.ones(sel.sum())])
    c, *_ = np.linalg.lstsq(m, z[sel], rcond=None)
    return w, float(np.hypot(c[0], c[1]) / a)


def load_ref(normalized_dir, source, config):
    path = normalized_dir / source / f"heave_rao_{config}.txt"
    _, data = load_standard(require_file(path, f"{source} reference"))
    data = np.atleast_2d(data)
    if data.size == 0 or data.shape[1] < 2 or not np.isfinite(data[:, :2]).all():
        raise ComparisonInputError(f"{source} reference: empty or non-finite RAO table {path}")
    return data[:, 0], data[:, 1]


def write_plot(output_dir, normalized_dir, config, ref, sim):
    """Standard verification RAO page: NL FK (Airy + Wheeler) vs MARIN."""
    w_ref, rao_ref = ref["marin"]
    w_sim, rao_sim = sim[CHECKED_MODEL]
    rao_sim_at_ref = np.interp(w_ref, w_sim[::-1], rao_sim[::-1])
    amp_errors = np.abs(rao_sim_at_ref / rao_ref - 1.0)
    extra_sources = {
        "NREL (WEC-Sim, nonlinear)": (*ref["nrel"], None),
        "InWave (linear)": (*ref[LINEAR_REF], None),
    }
    if "linear" in sim:
        extra_sources["SEA-Stack linear"] = (*sim["linear"], None)
    if "nlfk_hydrostatic" in sim:
        extra_sources["SEA-Stack NL FK (long-wave)"] = (*sim["nlfk_hydrostatic"], None)
    body = "Free Body" if config == "free" else "Optimum PTO"
    create_verification_rao_plot(
        w_ref, rao_ref, None,
        w_sim, rao_sim, None,
        title=f"Sphere Heave RAO, Steepness 0.01, {body} — NL FK vs MARIN",
        amp_label="Heave RAO (m/m)",
        output_path=str(output_dir / "plots" / f"sphere_rao_sweep_nl_{config}.png"),
        ref_label="MARIN (aNySIM, nonlinear)",
        sim_label="SEA-Stack NL FK (Airy + Wheeler)",
        amp_errors=amp_errors,
        ref_file_path=str(normalized_dir / "marin" / f"heave_rao_{config}.txt"),
        test_file_path=str(output_dir),
        extra_sources=extra_sources,
        error_thresholds=(BAND_WIDENING, 2.0 * BAND_WIDENING),
        legend_kwargs=dict(loc="lower right", ncol=2),
    )


def main():
    if len(sys.argv) != 3:
        print(f"Usage: {sys.argv[0]} <normalized_dir> <results_index_file>")
        sys.exit(1)
    normalized_dir = Path(sys.argv[1])
    results_dir = Path(sys.argv[2]).parent
    verdict = Verdict(TEST_NAME, results_dir / f"{TEST_NAME}.status.json")
    lines = []
    plot_jobs = []

    for config in CONFIGS:
        try:
            ref = {s: load_ref(normalized_dir, s, config) for s in NONLINEAR_REFS + [LINEAR_REF]}
        except (ComparisonInputError, ValueError) as e:
            verdict.fail(str(e))
            continue
        sim = {}
        for model in MODELS:
            pts = []
            for period in PERIODS:
                path = results_dir / f"{config}_T{period:04.1f}_{model}.txt"
                try:
                    pts.append(fit_rao(path, period))
                except ComparisonInputError as e:
                    verdict.fail(str(e))
            if len(pts) != len(PERIODS) or len(pts) != len(ref["marin"][0]):
                verdict.fail(f"{config} {model}: {len(pts)} usable result files for "
                             f"{len(ref['marin'][0])} reference periods")
                continue
            pts.sort(key=lambda p: -p[0])
            sim[model] = (np.array([p[0] for p in pts]), np.array([p[1] for p in pts]))
        if CHECKED_MODEL not in sim:
            continue

        lines += [f"### {'Free body' if config == 'free' else 'Optimum PTO damping'}", "",
                  "| T (s) | a (m) | MARIN | NREL | Band | InWave (lin) | SEA-Stack linear | "
                  "NL FK Airy | NL FK long-wave | In band |",
                  "|---|---|---|---|---|---|---|---|---|---|"]
        w_ref = ref["marin"][0]
        for i, w in enumerate(w_ref):
            j = int(np.argmin(np.abs(sim[CHECKED_MODEL][0] - w)))
            if abs(sim[CHECKED_MODEL][0][j] - w) > 1e-6:
                verdict.fail(f"{config}: no SEA-Stack result at w = {w:.4f} rad/s")
                continue
            m_val, n_val = ref["marin"][1][i], ref["nrel"][1][i]
            widen = BAND_WIDENING * 0.5 * (m_val + n_val)
            lo, hi = min(m_val, n_val) - widen, max(m_val, n_val) + widen
            vals = {model: sim[model][1][j] for model in sim}
            ok = lo <= vals[CHECKED_MODEL] <= hi
            period = 2 * np.pi / w
            tag = f"{config}_T{period:04.1f}"
            verdict.info(f"{tag}_nlfk_rao", vals[CHECKED_MODEL])
            verdict.info(f"{tag}_band_lo", lo)
            verdict.info(f"{tag}_band_hi", hi)
            verdict.require(ok, f"{config} T = {period:.1f} s: NL FK RAO {vals[CHECKED_MODEL]:.4f} "
                                f"in [{lo:.4f}, {hi:.4f}]")
            lines.append(
                f"| {period:.1f} | {0.5 * 0.01 * 9.81 * period ** 2:.2f} | {m_val:.4f} | {n_val:.4f} | "
                f"[{lo:.4f}, {hi:.4f}] | {ref[LINEAR_REF][1][i]:.4f} | {vals.get('linear', np.nan):.4f} | "
                f"{vals[CHECKED_MODEL]:.4f} | {vals.get('nlfk_hydrostatic', np.nan):.4f} | "
                f"{'yes' if ok else 'NO'} |")
        lines.append("")
        plot_jobs.append((config, ref, sim))

    summary = "\n".join(lines)
    print(summary)
    (results_dir / "summary.md").write_text(summary + "\n", encoding="utf-8")
    code = verdict.finish()

    for config, ref, sim in plot_jobs:
        try:
            write_plot(results_dir, normalized_dir, config, ref, sim)
        except Exception as e:
            print(f"Warning: {config} RAO plot not drawn ({e}); the verdict above stands")
    sys.exit(code)


if __name__ == "__main__":
    main()
