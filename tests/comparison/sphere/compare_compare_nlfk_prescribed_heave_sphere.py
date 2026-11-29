#!/usr/bin/env python3
"""
C3 (docs/theory/NONLINEAR_FROUDE_KRYLOV.md, section 9): SEA-Stack nonlinear
Froude-Krylov pressure force under prescribed heave vs the Giorgi & Ringwood
(2017) model, evaluated with nlfk_reference.py ("gr": deep-water Airy
pressure, waterline flat at the incident elevation on the body axis).

Pass criterion: RMS heave-force difference <= RMS_TOL_PCT of the force range,
for every case with kR <= KR_MAX (sphere and cylinder, a = 0.5 and 1.5 m).

Also reported (information): the difference from nlfk_reference.py's own
model ("airy_wheeler", exact geometry), which isolates mesh error.

Cases (test_compare_nlfk_prescribed_heave_sphere.cpp:129-145): sphere and
cylinder, T = 12, 20, 30 s, a = 0.5 and 1.5 m; each record samples two wave
periods, t = 2 T i / (kSamples - 1) for i = 0..kSamples - 1 (lines 45, 104-105).
A missing case is a FAIL, and at least one case must be checked.
"""

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.append(str(HERE.parent / "utilities"))
sys.path.append(str(HERE.parent.parent / "verification" / "utilities"))
from compare_template_internal import draw_plots, load_history, plot_comparison, status_verdict
from comparison_verdict import ComparisonInputError, require_coverage

import numpy as np

TEST_NAME = "compare_nlfk_prescribed_heave_sphere"
RMS_TOL_PCT = 2.0
KR_MAX = 0.15
RHO, G = 1000.0, 9.81
CASES = [f"{body}_T{period:02d}_a{amp}" for body in ("sphere", "cylinder") for period in (12, 20, 30)
         for amp in ("0p5", "1p5")]


def read_header(path):
    out = {}
    with open(path, encoding="utf-8") as f:
        for line in f:
            if not line.startswith("#"):
                break
            parts = line.lstrip("#").split()
            if len(parts) == 2:
                try:
                    out[parts[0]] = float(parts[1])
                except ValueError:
                    out[parts[0]] = parts[1]
    return out


def main():
    if len(sys.argv) != 2:
        print(f"Usage: {Path(__file__).name} <results_base_path>")
        sys.exit(1)
    base_dir = Path(sys.argv[1])
    try:
        import nlfk_reference as ref
    except ImportError as e:
        print(f"Cannot import nlfk_reference: {e}")
        sys.exit(77)

    bodies = {
        "sphere": ref.Sphere(radius=5.0, center=(0.0, 0.0, 2.0)),
        "cylinder": ref.VerticalCylinder(radius=3.0, z_bottom=-4.0, z_top=3.0),
    }
    verdict = status_verdict(base_dir, TEST_NAME)
    lines = ["| Body | T (s) | kR | a (m) | RMS vs G&R (% range) | RMS vs reference Airy (% range) | Checked |",
             "|---|---|---|---|---|---|---|"]
    files = sorted(base_dir.glob("*_T*_a*.txt"))
    names = sorted(p.stem for p in files)
    if names != sorted(CASES):
        verdict.fail(f"expected the result files {sorted(CASES)}, found {names}")
    worst = {}  # body -> (RMS vs G&R, plot inputs) of the checked case with the largest RMS
    for path in files:
        try:
            t, cols = load_history(path, path.name, columns=(1, 2))
            h = read_header(path)
            for key in ("body", "period_s", "wave_amplitude_m", "heave_amplitude_m"):
                if key not in h:
                    raise ComparisonInputError(f"{path.name}: header has no {key}")
            if h["body"] not in bodies:
                raise ComparisonInputError(f"{path.name}: unknown body {h['body']}")
            require_coverage(t, (0.0, 2.0 * h["period_s"]), f"{path.name} (two wave periods)")
        except ComparisonInputError as e:
            verdict.fail(str(e))
            continue
        body = bodies[h["body"]]
        z_cg, fz = cols[:, 0], cols[:, 1]
        wave = ref.IncidentWave.regular(h["wave_amplitude_m"], h["period_s"], g=G, rho=RHO)
        f_gr = np.array([ref.pressure_force(body, (0.0, 0.0, z), wave, ti, "gr")[2] for ti, z in zip(t, z_cg)])
        f_aw = np.array([ref.pressure_force(body, (0.0, 0.0, z), wave, ti, "airy_wheeler")[2]
                         for ti, z in zip(t, z_cg)])
        rng = f_gr.max() - f_gr.min()
        rms_gr = 100.0 * np.sqrt(np.mean((fz - f_gr) ** 2)) / rng
        rms_aw = 100.0 * np.sqrt(np.mean((fz - f_aw) ** 2)) / rng
        kr = wave.k[0] * body.radius
        checked = kr <= KR_MAX
        key = path.stem
        verdict.info(f"{key}_rms_vs_gr_pct", rms_gr)
        verdict.info(f"{key}_rms_vs_reference_airy_pct", rms_aw)
        lines.append(f"| {h['body']} | {h['period_s']:g} | {kr:.3f} | {h['wave_amplitude_m']:g} | {rms_gr:.2f} | "
                     f"{rms_aw:.2f} | {'yes' if checked else 'info'} |")
        if checked:
            verdict.compare(f"{key}: RMS vs G&R (% of range)", rms_gr, max_value=RMS_TOL_PCT, record=False)
        if checked and rms_gr > worst.get(h["body"], (-1.0,))[0]:
            worst[h["body"]] = (rms_gr, key, h, t, f_gr, fz)

    summary = "\n".join(lines)
    print(summary)
    (base_dir / "summary.md").write_text(summary + "\n", encoding="utf-8")
    code = verdict.finish()

    def plots():
        for body, (rms_gr, key, h, t, f_gr, fz) in sorted(worst.items()):
            plot_comparison(
                t, f_gr / 1e3, fz / 1e3,
                label_a="Giorgi & Ringwood (2017)",
                label_b="SEA-Stack NL FK (mesh)",
                title=(f"C3: {body.capitalize()}, T = {h['period_s']:g} s, a = {h['wave_amplitude_m']:g} m, "
                       f"Heave {h['heave_amplitude_m']:g} m (RMS {rms_gr:.2f}% of Range)"),
                y_label="Vertical pressure force (kN)",
                output_path=str(base_dir / "plots" / f"c3_{key}_force.png"),
                test_name_full=TEST_NAME,
            )

    draw_plots(plots)
    sys.exit(code)


if __name__ == "__main__":
    main()
