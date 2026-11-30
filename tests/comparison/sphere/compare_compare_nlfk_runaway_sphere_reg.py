#!/usr/bin/env python3
"""
C4 (docs/theory/NONLINEAR_FROUDE_KRYLOV.md, section 9): IEA sphere, H = 10 m,
T = 8 s, free heave.

Pass criteria:
  - both NL FK models keep the heave within +/-(draft + amplitude) = +/-10 m
    and never trip the divergence guard;
  - the calm-water nonlinear hydrostatics run logs the Stage 1 warning about
    nonlinear hydrostatics in waves, and the NL FK runs do not.
Reported for information: heave range of all four models (the calm-water run
is expected to leave the water, as in the original report).

When a run trips the divergence guard (ChronoForceAttacher), all hydro forces
are zeroed from then on and the body falls freely. The heave range is
therefore taken up to the divergence time only.

Every heave record must cover the whole run, 0 to HeaveCase::t_end = 80 s
(test_compare_nlfk_runaway_sphere_reg.cpp:50; nlfk_sphere_heave.h:148-153
writes t = 0 and then every dt = 0.01 s step while t < t_end - dt/2). Each
model must have its NLFK_RUN section in run.log.
"""

import re
import sys
from pathlib import Path

sys.path.append(str(Path(__file__).parent.parent / "utilities"))
from compare_template_internal import draw_plots, load_history, plot_comparison, status_verdict
from comparison_verdict import ComparisonInputError, history, require_coverage

import numpy as np

TEST_NAME = "compare_nlfk_runaway_sphere_reg"
RUN_WINDOW = (0.0, 80.0)  # s, test_compare_nlfk_runaway_sphere_reg.cpp:50
TIME_STEP = 0.01          # s, HeaveCase::dt default, nlfk_sphere_heave.h:60
HEAVE_LIMIT_M = 10.0  # draft 5 m + wave amplitude 5 m
MODELS = ["linear", "nl_hydrostatics", "nlfk_airy_wheeler", "nlfk_hydrostatic"]
MODEL_LABELS = {
    "linear": "Linear",
    "nl_hydrostatics": "NL hydrostatics (calm water)",
    "nlfk_airy_wheeler": "NL FK (Airy + Wheeler)",
    "nlfk_hydrostatic": "NL FK (long-wave)",
}
NLFK = ("nlfk_airy_wheeler", "nlfk_hydrostatic")
CALM_WATER_WARNING = "nonlinear hydrostatics combined with waves"
# A tripped guard, in the wording of v1.2.0 ("stopped by the divergence guard")
# or of earlier versions ("divergence detected"), or an invalid force.
DIVERGENCE = re.compile(r"(?:Simulation stopped by the divergence guard|Simulation divergence detected|"
                        r"Invalid force detected) at t=([-+0-9.eE]+)")


def log_sections(path):
    """{model: log text} split at the NLFK_RUN markers."""
    sections, current = {}, None
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if "NLFK_RUN " in line:
            current = line.split("NLFK_RUN ", 1)[1].strip()
            sections[current] = ""
        elif current:
            sections[current] += line + "\n"
    return sections


def main():
    if len(sys.argv) != 2:
        print(f"Usage: {Path(__file__).name} <results_base_path>")
        sys.exit(1)
    base_dir = Path(sys.argv[1])
    verdict = status_verdict(base_dir, TEST_NAME)

    log = base_dir / "run.log"
    sections = log_sections(log) if log.exists() else {}
    if not log.exists():
        verdict.fail("run.log missing")
    else:
        for model in MODELS:
            if model not in sections:
                verdict.fail(f"run.log has no NLFK_RUN {model} section")

    lines = ["| Model | Heave min (m) | Heave max (m) | Divergence guard tripped at (s) | Checked |",
             "|---|---|---|---|---|"]
    heave = {}  # model -> (time, heave) up to the divergence time
    divergence = {}
    for model in MODELS:
        path = base_dir / f"runaway_{model}_heave.txt"
        match = DIVERGENCE.search(sections.get(model, ""))
        t_div = float(match.group(1)) if match else None
        try:
            t, z = load_history(path, f"{model} heave")
            require_coverage(t, RUN_WINDOW, f"{model} heave", tolerance=TIME_STEP)
            kept = t <= t_div if t_div is not None else np.ones(t.size, dtype=bool)
            t, z = history(t[kept], z[kept], f"{model} heave up to the divergence time")
        except ComparisonInputError as e:
            verdict.fail(str(e))
            continue
        heave[model] = (t, z)
        divergence[model] = t_div
        verdict.info(f"{model}_heave_min_m", float(z.min()))
        verdict.info(f"{model}_heave_max_m", float(z.max()))
        if t_div is None:
            verdict.metrics[f"{model}_divergence_time_s"] = None  # the guard did not trip
        else:
            verdict.info(f"{model}_divergence_time_s", t_div)
        checked = model in NLFK
        lines.append(f"| {model} | {z.min():+.2f} | {z.max():+.2f} | "
                     f"{'-' if t_div is None else f'{t_div:.2f}'} | {'yes' if checked else 'info'} |")
        if checked:
            verdict.require(t_div is None, f"{model}: divergence guard not tripped"
                            + ("" if t_div is None else f" (tripped at t = {t_div:.2f} s)"))
            verdict.compare(f"{model}: max |heave| (m)", np.max(np.abs(z)), max_value=HEAVE_LIMIT_M,
                            record=False)

    if sections:
        warned = {m: CALM_WATER_WARNING in sections.get(m, "") for m in MODELS}
        lines += ["", "| Model | Calm-water warning logged |", "|---|---|"]
        lines += [f"| {m} | {'yes' if warned[m] else 'no'} |" for m in MODELS]
        verdict.require(warned["nl_hydrostatics"],
                        "calm-water nonlinear hydrostatics run logged the waves warning")
        for m in NLFK:
            verdict.require(not warned[m], f"{m} run did not log the calm-water warning")

    summary = "\n".join(lines)
    print(summary)
    (base_dir / "summary.md").write_text(summary + "\n", encoding="utf-8")
    code = verdict.finish()

    def plots():
        if "linear" not in heave:
            return
        t_lin, z_lin = heave["linear"]
        for model in MODELS[1:]:
            if model not in heave:
                continue
            t, z = heave[model]
            n = min(len(t), len(t_lin))  # plot only, up to the divergence time
            t_div = divergence[model]
            cut = f" (Diverges at t = {t_div:.1f} s)" if t_div is not None else ""
            plot_comparison(
                t_lin[:n], z_lin[:n], z[:n],
                label_a=MODEL_LABELS["linear"],
                label_b=MODEL_LABELS[model],
                title=f"C4: {MODEL_LABELS[model]} vs Linear, H = 10 m, T = 8 s{cut}",
                y_label="Heave (m)",
                output_path=str(base_dir / "plots" / f"c4_{model}_vs_linear_heave.png"),
                test_name_full=TEST_NAME,
            )

    draw_plots(plots)
    sys.exit(code)


if __name__ == "__main__":
    main()
