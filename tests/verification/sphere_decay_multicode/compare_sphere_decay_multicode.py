#!/usr/bin/env python3
"""
Sphere Decay Multi-Code Verification -- compare SEA-Stack heave decay against
multiple reference codes (ProteusDS, InWave, Marin, NREL CFD, WavEC).

Every reference listed in REFERENCE_SOURCES is required; a missing or invalid
one is a FAIL.

Comparison window: COMPARISON_WINDOW, from the first recorded step
(dt = 0.015 s) to 40 s, the end of the short run GetSimDuration(40, 100)
(test_sphere_decay_multicode.cpp:44-46, 69-72) and of the reference records.
Both histories are interpolated linearly onto a uniform grid of
min(reference samples, SEA-Stack samples) points spanning the window.

Usage (called automatically by CTest):
    python compare_sphere_decay_multicode.py <normalized_dir> <results_file>
"""

import sys
import os
from pathlib import Path

# Import compare_template before numpy so missing deps exit 77 (CTest skip), not 1.
sys.path.append(os.path.join(os.path.dirname(__file__), '../../regression/utilities'))
from compare_template import create_comparison_plot

import numpy as np

from comparison_verdict import ComparisonInputError, Verdict, align_window, history, require_file

sys.path.append(os.path.join(os.path.dirname(__file__), '../../../data/verification'))
from normalize_utils import load_and_normalize

# Two-tier cross-code tolerances: PASS (tight) / WARN (loose) / FAIL (beyond loose).
MULTICODE_TOL_PASS   = (5e-2, 1.0)
MULTICODE_TOL_WARN   = (1e-1, 3.0)     # generous for nonlinear codes like Marin

COMPARISON_WINDOW = (0.015, 40.0)  # s, see the module docstring

# Source key (directory name) -> display label for plots
CODE_DISPLAY_NAMES = {
    'proteusds': 'ProteusDS',
    'inwave': 'InWave',
    'marin': 'Marin',
    'wavec': 'Wavec',
    'nrel_cfd': 'NREL_CFD',
}

REFERENCE_SOURCES = [
    ('proteusds', 'heave_decay.txt', MULTICODE_TOL_PASS, MULTICODE_TOL_WARN),
    ('inwave',    'heave_decay.txt', MULTICODE_TOL_PASS, MULTICODE_TOL_WARN),
    ('marin',     'heave_decay.txt', MULTICODE_TOL_PASS, MULTICODE_TOL_WARN),
    ('wavec',     'heave_decay.txt', MULTICODE_TOL_PASS, MULTICODE_TOL_WARN),
    ('nrel_cfd',  'heave_decay.txt', MULTICODE_TOL_PASS, MULTICODE_TOL_WARN),
]


def load_seastack(results_file):
    """Load SEA-Stack decay output and convert to displacement from equilibrium.

    SEA-Stack outputs absolute CG z-position; reference data is displacement
    from equilibrium.  Estimate equilibrium from the tail of the signal (same
    method as normalize.py uses for multicode raw exports under
    data/verification/sphere_decay_multicode/raw/hydrochrono/ — not the core
    regression `ss_ref_*.txt` pipeline).
    """
    require_file(results_file, "SEA-Stack result")
    try:
        data = np.loadtxt(results_file, skiprows=1, ndmin=2)
    except ValueError as e:
        raise ComparisonInputError(f"SEA-Stack result: cannot read {results_file} ({e})") from e
    if data.shape[1] < 2:
        raise ComparisonInputError(f"SEA-Stack result: {results_file} has fewer than 2 columns")
    t, z = history(data[:, 0], data[:, 1], "SEA-Stack result")
    n_tail = max(1, len(z) // 10)
    eq_z = np.mean(z[-n_tail:])
    print(f"  SEA-Stack equilibrium estimate: {eq_z:.4f} m")
    return t, z - eq_z


def load_reference(ref_file, what):
    """Load normalized reference data via the normalization layer."""
    t, cols, meta = load_and_normalize(require_file(ref_file, what))
    if not meta['units'].startswith('s,'):
        raise ComparisonInputError(f"{what}: unexpected time unit in {ref_file}")
    return history(t, cols[:, 0], what)


def resample_on_window(t_ref, y_ref, t_test, y_test, window, what):
    """Both signals on a uniform grid of min(len(t_ref), len(t_test)) points
    spanning the declared window; each history must cover the window."""
    t_common = np.linspace(window[0], window[1], min(len(t_ref), len(t_test)))
    return align_window(t_ref, y_ref, t_test, y_test, window, what, grid=t_common)


def main():
    if len(sys.argv) < 3:
        print(f"Usage: {sys.argv[0]} <normalized_dir> <results_file>")
        sys.exit(1)

    normalized_dir = Path(sys.argv[1])
    results_file = Path(sys.argv[2])
    output_dir = results_file.parent / "plots"
    verdict = Verdict("sphere_decay_multicode", results_file.parent / "sphere_decay_multicode.status.json")

    try:
        t_test, y_test = load_seastack(results_file)
    except ComparisonInputError as e:
        verdict.fail(str(e))
        sys.exit(verdict.finish())
    print(f"SEA-Stack data: {len(t_test)} points, t=[{t_test[0]:.2f}, {t_test[-1]:.2f}]")

    overlay_sources = {'SEA-Stack': (t_test, y_test)}

    for source_name, filename, tol_pass, tol_warn in REFERENCE_SOURCES:
        ref_file = normalized_dir / source_name / filename
        try:
            t_ref, y_ref = load_reference(ref_file, f"{source_name} reference")
            t_common, y_ref_i, y_test_i = resample_on_window(t_ref, y_ref, t_test, y_test, COMPARISON_WINDOW,
                                                             source_name)
        except ComparisonInputError as e:
            verdict.fail(str(e))
            continue
        print(f"  {source_name}: {len(t_ref)} points, t=[{t_ref[0]:.2f}, {t_ref[-1]:.2f}]")
        overlay_sources[source_name] = (t_ref, y_ref)

        err = y_ref_i - y_test_i
        l2 = np.linalg.norm(err) / len(err)
        linf = np.linalg.norm(err, np.inf)

        # PASS within the tight limits, WARN within the loose ones, FAIL beyond.
        verdict.compare(f"{source_name}_l2", float(l2), max_value=tol_warn[0], warn_max=tol_pass[0])
        verdict.compare(f"{source_name}_linf", float(linf), max_value=tol_warn[1], warn_max=tol_pass[1])
        print(f"  {source_name}: L2={l2:.2e} (pass {tol_pass[0]:.0e} / warn {tol_warn[0]:.0e}), "
              f"Linf={linf:.2e} (pass {tol_pass[1]:.0e} / warn {tol_warn[1]:.0e})")

    code = verdict.finish()

    # Plots after the verdict: first available reference as primary; others as extra overlays
    ref_sources = [(s[0], s[1]) for s in REFERENCE_SOURCES if s[0] in overlay_sources]
    if ref_sources:
        primary_source = ref_sources[0][0]
        t_ref, y_ref = overlay_sources[primary_source]
        try:
            output_dir.mkdir(parents=True, exist_ok=True)
            t_c, y_ref_i, y_test_i = resample_on_window(t_ref, y_ref, t_test, y_test, COMPARISON_WINDOW,
                                                        primary_source)
            ref_data  = np.column_stack([t_c, y_ref_i])
            test_data = np.column_stack([t_c, y_test_i])
            extra = {}
            for name, (t_src, y_src) in overlay_sources.items():
                if name in ('SEA-Stack', primary_source):
                    continue
                tc, yi, _ = resample_on_window(t_src, y_src, t_test, y_test, COMPARISON_WINDOW, name)
                display = CODE_DISPLAY_NAMES.get(name, name.replace('_', ' ').title())
                extra[display] = np.column_stack([tc, yi])
            create_comparison_plot(
                ref_data, test_data,
                test_name="Sphere Decay Verification - Multicode",
                output_dir=str(output_dir),
                ref_file_path=str(normalized_dir),
                test_file_path=str(results_file.parent),
                y_label="Heave displacement from equilibrium (m)",
                ref_label=CODE_DISPLAY_NAMES.get(primary_source, primary_source.replace('_', ' ').title()),
                extra_sources=extra if extra else None,
            )
        except Exception as e:
            print(f"  Warning: comparison plot failed ({e}); the verdict above stands")

    sys.exit(code)


if __name__ == '__main__':
    main()
