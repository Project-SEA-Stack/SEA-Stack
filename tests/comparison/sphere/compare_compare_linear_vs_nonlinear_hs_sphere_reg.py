#!/usr/bin/env python3
"""
Comparison script: linear hydrostatics, calm-water nonlinear hydrostatics and
nonlinear Froude-Krylov (NL FK) on the IEA sphere in regular waves (heave
only, T = 8 s).

Two series:
  - free sphere (no PTO): linear, calm-water nonlinear and NL FK at
    H = 0.2, 1, 2, 5 m;
  - optimum heave PTO (633,980 N s/m): linear and NL FK at H = 0.5, 1, 2, 5, 6 m.

Steady-state heave amplitude and phase are fitted by least squares on
[cos wt, sin wt, 1] over the last N_FIT_PERIODS wave periods.

Pass criteria (each model against linear):
  - free, calm-water nonlinear at H = 0.2 m: within CALM_AMP_TOL_PCT
    amplitude and PHASE_TOL_DEG phase;
  - free and PTO, NL FK at H = 1 m (H / (g T^2) = 0.0016), and PTO at
    H = 0.5 m: within NLFK_AMP_TOL_PCT amplitude and PHASE_TOL_DEG phase;
  - PTO, NL FK at H = 6 m: below linear by GAP_MIN_PCT to GAP_MAX_PCT
    (IEA OES Task 10, H = 6.28 m: weakly nonlinear 0.665 vs linear 0.69, -3.6%).
Other cases are reported for information. The calm-water model uses
calm-water buoyancy with linear excitation, so it drifts from linear as the
motion grows; NL FK integrates the incident-wave pressure on the wetted hull.
Without a PTO the sphere follows the wave, so NL FK stays close to linear.

Fit window: the last N_FIT_PERIODS periods before the configured end
kRampDuration + kSteadyPeriods * kWavePeriod = 140 s
(test_compare_linear_vs_nonlinear_hs_sphere_reg.cpp:55-58, 157-158; the loop
stops at t < end - dt/2, so the last sample is within one step of the end).
"""

import sys
from pathlib import Path

sys.path.append(str(Path(__file__).parent.parent / "utilities"))
from compare_template_internal import (
    HAS_MATPLOTLIB,
    draw_plots,
    load_history,
    require_fit_window,
    status_verdict,
)
from comparison_verdict import ComparisonInputError

import numpy as np

if HAS_MATPLOTLIB:
    import matplotlib.pyplot as plt

TEST_NAME = "compare_linear_vs_nonlinear_hs_sphere_reg"
N_FIT_PERIODS = 10
# Generator constants, test_compare_linear_vs_nonlinear_hs_sphere_reg.cpp:55-58.
WAVE_PERIOD = 8.0     # s
TIME_STEP = 0.01      # s
RAMP_DURATION = 20.0  # s
STEADY_PERIODS = 15.0
END_TIME = RAMP_DURATION + STEADY_PERIODS * WAVE_PERIOD  # s, line 157
CALM_AMP_TOL_PCT = 1.0
NLFK_AMP_TOL_PCT = 2.0
PHASE_TOL_DEG = 1.0
GAP_MIN_PCT = -8.0
GAP_MAX_PCT = -1.0

LABELS = {
    "linear": "Linear hydrostatics",
    "nonlinear": "Calm-water nonlinear hydrostatics",
    "nlfk": "Nonlinear Froude-Krylov",
}
COLORS = {"linear": "C0", "nonlinear": "C1", "nlfk": "C2"}
# Each check: (amplitude tag, model) -> (min %, max %) on model / linear - 1,
# plus |phase| <= PHASE_TOL_DEG unless the entry says otherwise.
SERIES = [
    {
        "name": "free",
        "title": "no PTO",
        "tags": ["a0p1", "a0p5", "a1p0", "a2p5"],
        "models": ["nonlinear", "nlfk"],
        "checks": {
            ("a0p1", "nonlinear"): (-CALM_AMP_TOL_PCT, CALM_AMP_TOL_PCT, True),
            ("a0p5", "nlfk"): (-NLFK_AMP_TOL_PCT, NLFK_AMP_TOL_PCT, True),
        },
    },
    {
        "name": "pto",
        "title": "optimum PTO 633,980 N s/m",
        "tags": ["pto_a0p25", "pto_a0p5", "pto_a1p0", "pto_a2p5", "pto_a3p0"],
        "models": ["nlfk"],
        "checks": {
            ("pto_a0p25", "nlfk"): (-NLFK_AMP_TOL_PCT, NLFK_AMP_TOL_PCT, True),
            ("pto_a0p5", "nlfk"): (-NLFK_AMP_TOL_PCT, NLFK_AMP_TOL_PCT, True),
            ("pto_a3p0", "nlfk"): (GAP_MIN_PCT, GAP_MAX_PCT, False),
        },
    },
]


def read_header_value(path, key):
    with open(path, encoding="utf-8") as f:
        for line in f:
            parts = line.lstrip("#").split()
            if line.startswith("#") and len(parts) == 2 and parts[0] == key:
                return float(parts[1])
    raise ComparisonInputError(f"{key} not found in {path}")


def load_fit_record(path, what, w):
    """Validated (time, heave) of a result file that covers the declared fit window."""
    t, z = load_history(path, what)
    require_fit_window(t, END_TIME, N_FIT_PERIODS, w, TIME_STEP, what)
    return t, z


def fit_harmonic(t, y, w):
    """Return (Z, mean) with y ~ Re{Z exp(i w t)} + mean."""
    a = np.column_stack([np.cos(w * t), np.sin(w * t), np.ones_like(t)])
    c, *_ = np.linalg.lstsq(a, y, rcond=None)
    return c[0] - 1j * c[1], c[2]


def main():
    if len(sys.argv) != 2:
        print(f"Usage: {Path(__file__).name} <results_base_path>")
        sys.exit(1)
    base_dir = Path(sys.argv[1])

    verdict = status_verdict(base_dir, TEST_NAME)
    lines = [
        "| Series | Wave height H (m) | Linear heave amp (m) | Model | Model heave amp (m) | "
        "Model / linear - 1 (%) | Phase model - linear (deg) | Model mean offset (m) | Checked |",
        "|---|---|---|---|---|---|---|---|---|",
    ]
    sweeps = {}
    case_plots = []  # (series, tag, amplitude, omega, last time, curves)
    for s in SERIES:
        sweep = {"H": [], "linear": [], **{m: [] for m in s["models"]}}
        sweeps[s["name"]] = sweep
        for tag in s["tags"]:
            file_lin = base_dir / f"{tag}_linear_heave.txt"
            try:
                t, z_lin = load_history(file_lin, f"{tag} linear heave")
                amp = read_header_value(file_lin, "wave_amplitude_m")
                w = read_header_value(file_lin, "omega_rad_s")
                require_fit_window(t, END_TIME, N_FIT_PERIODS, w, TIME_STEP, f"{tag} linear heave")
            except (ComparisonInputError, OSError) as e:
                verdict.fail(str(e))
                continue
            sel = t >= t[-1] - N_FIT_PERIODS * 2.0 * np.pi / w
            zl, _ = fit_harmonic(t[sel], z_lin[sel], w)
            verdict.info(f"{tag}_linear_amp_m", float(abs(zl)))
            sweep["H"].append(2.0 * amp)
            sweep["linear"].append(abs(zl) / amp)
            curves = {"linear": (t, z_lin)}

            for model in s["models"]:
                path = base_dir / f"{tag}_{model}_heave.txt"
                try:
                    tm, zm_t = load_fit_record(path, f"{tag} {model} heave", w)
                except ComparisonInputError as e:
                    verdict.fail(str(e))
                    sweep[model].append(np.nan)
                    continue
                selm = tm >= tm[-1] - N_FIT_PERIODS * 2.0 * np.pi / w
                zm, mean_m = fit_harmonic(tm[selm], zm_t[selm], w)
                amp_err = 100.0 * (abs(zm) / abs(zl) - 1.0)
                phase_err = float(np.degrees(np.angle(zm / zl)))
                verdict.info(f"{tag}_{model}_amp_m", float(abs(zm)))
                verdict.info(f"{tag}_{model}_amp_diff_pct", float(amp_err))
                verdict.info(f"{tag}_{model}_phase_diff_deg", phase_err)
                verdict.info(f"{tag}_{model}_mean_m", float(mean_m))
                sweep[model].append(abs(zm) / amp)
                curves[model] = (tm, zm_t)
                check = s["checks"].get((tag, model))
                lines.append(
                    f"| {s['name']} | {2.0 * amp:.1f} | {abs(zl):.4f} | {LABELS[model]} | {abs(zm):.4f} | "
                    f"{amp_err:+.3f} | {phase_err:+.3f} | {mean_m:+.4f} | {'yes' if check else 'info'} |"
                )
                if check:
                    lo, hi, check_phase = check
                    verdict.require(lo <= amp_err <= hi,
                                    f"{tag} {model}: amplitude difference in [{lo:g}, {hi:g}] %")
                    if check_phase:
                        verdict.compare(f"{tag} {model}: |phase difference| (deg)", abs(phase_err),
                                        max_value=PHASE_TOL_DEG, record=False)
            case_plots.append((s, tag, amp, w, t[-1], curves))

    summary = "\n".join(lines)
    print(summary)
    (base_dir / "summary.md").write_text(summary + "\n", encoding="utf-8")

    if verdict.status == "FAIL":
        verdict.note(
            f"Against linear: calm-water nonlinear at H = 0.2 m within {CALM_AMP_TOL_PCT:g} % amplitude; "
            f"NL FK at H = 1 m (free and PTO) and H = 0.5 m (PTO) within {NLFK_AMP_TOL_PCT:g} %; "
            f"all within {PHASE_TOL_DEG:g} deg phase. With PTO at H = 6 m, NL FK must be "
            f"{-GAP_MAX_PCT:g} to {-GAP_MIN_PCT:g} % below linear."
        )
    code = verdict.finish()
    if HAS_MATPLOTLIB:
        draw_plots(lambda: make_plots(base_dir, sweeps, case_plots))
    sys.exit(code)


def make_plots(base_dir, sweeps, case_plots):
    for s, tag, amp, w, t_end, curves in case_plots:
        fig, ax = plt.subplots(figsize=(10, 4))
        for model, (tc, zc) in curves.items():
            ax.plot(tc, zc, label=LABELS[model], lw=1.0, color=COLORS[model])
        ax.set_xlim(t_end - 4 * 2.0 * np.pi / w, t_end)
        ax.set_xlabel("Time (s)")
        ax.set_ylabel("Heave from equilibrium (m)")
        ax.set_title(f"IEA sphere, regular waves H = {2.0 * amp:g} m, "
                     f"T = {2.0 * np.pi / w:g} s, {s['title']}")
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right")
        (base_dir / "plots").mkdir(parents=True, exist_ok=True)
        fig.tight_layout()
        fig.savefig(base_dir / "plots" / f"{tag}_heave_comparison.png", dpi=120)
        plt.close(fig)

    fig, axes = plt.subplots(1, len(SERIES), figsize=(11, 4))
    markers = {"linear": "o-", "nonlinear": "s--", "nlfk": "^-"}
    for ax, s in zip(axes, SERIES):
        sweep = sweeps[s["name"]]
        for model in ["linear"] + s["models"]:
            if len(sweep[model]) == len(sweep["H"]):
                ax.plot(sweep["H"], sweep[model], markers[model], color=COLORS[model],
                        label=LABELS[model])
        ax.set_xlabel("Wave height H (m)")
        ax.set_ylabel("Heave amplitude / wave amplitude (-)")
        ax.set_title(f"IEA sphere heave, T = 8 s, {s['title']}")
        ax.grid(True, alpha=0.3)
        ax.legend()
    (base_dir / "plots").mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(base_dir / "plots" / "amplitude_sweep.png", dpi=120)
    plt.close(fig)


if __name__ == "__main__":
    main()
