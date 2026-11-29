#!/usr/bin/env python3
"""
Sphere RAO Sweep Verification -- extract heave RAO from SEA-Stack regular-wave
results and compare against multicode reference data.

All N_CONDITIONS histories and every reference in REFERENCE_SOURCES are
required; a missing, empty or invalid one is a FAIL. The RAO is extracted
from the last half of each history (rao_extraction.extract_rao), after
checking that the history covers the simulated duration its generator was
configured for: test_sphere_reg_waves.cpp:81-83, 147-153 steps dt = 0.015 s
while t < GetSimDuration(240, 800) - dt/2 and records each step.

Usage (called automatically by CTest):
    python compare_sphere_rao_sweep.py <normalized_dir> <regression_input_dir> <verification_output_dir>

    normalized_dir:         data/verification/sphere_rao_sweep/normalized
    regression_input_dir:  directory containing results_sphere_reg_waves_N.txt (where to read from)
    verification_output_dir: directory where verification outputs should be written
"""

import sys
import os
from pathlib import Path

sys.path.append(os.path.join(os.path.dirname(__file__), '..', '..', 'regression', 'utilities'))
import compare_template  # noqa: F401  (adds tests/utilities to sys.path; exits early without NumPy)

import numpy as np

from comparison_verdict import (ComparisonInputError, Verdict, history, interp_covered, require_coverage,
                                require_file, sim_duration)

sys.path.append(os.path.join(os.path.dirname(__file__), '..', 'utilities'))
from rao_extraction import extract_rao
from verification_plot import create_verification_rao_plot

sys.path.append(os.path.join(os.path.dirname(__file__), '..', '..', '..', 'data', 'verification'))
from normalize_utils import load_standard

N_CONDITIONS = 10
PRIMARY_REF = 'inwave'
DISPLAY_NAMES = {
    'inwave_hotint': 'InWave-HOTINT',
    'inwave': 'InWave',
    'marin': 'Marin',
    'nrel': 'NREL',
    'proteusds': 'ProteusDS',
}
REFERENCE_SOURCES = sorted(DISPLAY_NAMES)  # each must provide <source>/heave_rao.txt

RAO_TOL_PASS = 0.15
RAO_TOL_WARN = 0.30

TIME_STEP = 0.015  # s, test_sphere_reg_waves.cpp:81


def parse_result_header(filepath):
    """Parse wave amplitude and omega from a SEA-Stack result file header."""
    wave_amp = None
    omega = None
    with open(filepath, 'r') as f:
        for line in f:
            if line.startswith('Wave amplitude'):
                wave_amp = float(line.split('\t')[-1].strip())
            elif line.startswith('Wave omega'):
                omega = float(line.split('\t')[-1].strip())
            if wave_amp is not None and omega is not None:
                break
    return wave_amp, omega


def load_result_timeseries(filepath):
    """Load time and response columns, skipping the header."""
    lines = []
    with open(filepath, 'r') as f:
        for line in f:
            stripped = line.strip()
            if stripped and stripped[0].isdigit():
                lines.append(stripped)
            elif stripped.startswith('-') and len(stripped) > 2:
                continue
    if not lines:
        raise ComparisonInputError(f"{filepath.name}: no samples")
    data = np.loadtxt(lines, ndmin=2)
    return history(data[:, 0], data[:, 1], filepath.name)


def require_run_duration(time, duration, what):
    """The history must cover the generator's simulated duration [0, duration]
    (first sample one step after 0, last within one step of the end) and not
    run past it."""
    require_coverage(time, (0.0, duration), what, tolerance=TIME_STEP)
    if time[-1] > duration + TIME_STEP:
        raise ComparisonInputError(f"{what}: the history ends at {time[-1]:g} s, after the configured "
                                   f"{duration:g} s; it is not from this configuration")


def load_rao_table(rao_file, what):
    """Sorted (omega, amplitude) of a normalized RAO table; it must be finite and non-empty."""
    meta, data = load_standard(require_file(rao_file, what))
    data = np.atleast_2d(data)
    if data.size == 0 or data.shape[1] < 2:
        raise ComparisonInputError(f"{what}: empty RAO table {rao_file}")
    omega_ref = data[:, 0]
    amp_ref = data[:, 1]
    if not (np.isfinite(omega_ref).all() and np.isfinite(amp_ref).all()):
        raise ComparisonInputError(f"{what}: non-finite value in {rao_file}")
    sort_r = np.argsort(omega_ref)
    return omega_ref[sort_r], amp_ref[sort_r]


def main():
    if len(sys.argv) != 4:
        print(f"Usage: {sys.argv[0]} <normalized_dir> <regression_input_dir> <verification_output_dir>")
        sys.exit(1)

    normalized_dir = Path(sys.argv[1])
    regression_input_dir = Path(sys.argv[2])  # Where to read regression test outputs from
    verification_output_dir = Path(sys.argv[3])  # Where to write verification outputs
    output_dir = verification_output_dir / "plots"
    verdict = Verdict("sphere_rao_sweep", verification_output_dir / "sphere_rao_sweep.status.json")
    duration = sim_duration(240.0, 800.0)  # test_sphere_reg_waves.cpp:83

    sim_omegas, sim_amps, sim_phases = [], [], []
    found_conditions = 0

    for n in range(1, N_CONDITIONS + 1):
        result_file = regression_input_dir / f"results_sphere_reg_waves_{n}.txt"
        try:
            require_file(result_file, f"condition {n} result")
            wave_amp, omega = parse_result_header(result_file)
            if not all(x is not None and np.isfinite(x) and x > 0 for x in (wave_amp, omega)):
                raise ComparisonInputError(f"condition {n}: could not parse wave amplitude and omega from the header")
            time, heave = load_result_timeseries(result_file)
            require_run_duration(time, duration, f"condition {n} result")
            result = extract_rao(time, heave, omega, wave_amp)
        except (ComparisonInputError, ValueError) as e:
            verdict.fail(f"condition {n}: {e}")
            continue
        sim_omegas.append(omega)
        sim_amps.append(result['rao_amplitude'])
        sim_phases.append(result['rao_phase'])
        found_conditions += 1

        stat = "OK" if result['stationarity_ok'] else "WARN(non-stationary)"
        print(f"  Condition {n}: T={2*np.pi/omega:.1f}s, "
              f"RAO={result['rao_amplitude']:.4f}, phase={np.degrees(result['rao_phase']):.1f}deg [{stat}]")

    if found_conditions != N_CONDITIONS:
        verdict.note(f"Expected {N_CONDITIONS} wave conditions, found {found_conditions}")
        sys.exit(verdict.finish())

    sim_omega = np.array(sim_omegas)
    sim_amp = np.array(sim_amps)
    sim_phase = np.array(sim_phases)

    sort_idx = np.argsort(sim_omega)
    sim_omega = sim_omega[sort_idx]
    sim_amp = sim_amp[sort_idx]
    sim_phase = sim_phase[sort_idx]

    ref_sources = {}
    unusable = set()
    for dirname in sorted(normalized_dir.iterdir()) if normalized_dir.is_dir() else []:
        if not dirname.is_dir():
            continue
        rao_file = dirname / 'heave_rao.txt'
        if not rao_file.exists():
            continue
        try:
            omega_ref, amp_ref = load_rao_table(rao_file, f"{dirname.name} reference")
        except (ComparisonInputError, ValueError) as e:
            verdict.fail(str(e))
            unusable.add(dirname.name)
            continue
        ref_sources[dirname.name] = (omega_ref, amp_ref, None)
    for name in REFERENCE_SOURCES:
        if name not in ref_sources and name not in unusable:
            verdict.fail(f"reference not found: {normalized_dir / name / 'heave_rao.txt'}")

    primary_key = PRIMARY_REF
    if primary_key not in ref_sources:
        verdict.note(f"Missing primary reference: {primary_key}")
        sys.exit(verdict.finish())

    ref_omega, ref_amp, _ = ref_sources[primary_key]

    extra_sources = {}
    for name, (w, a, p) in ref_sources.items():
        if name == primary_key:
            continue
        display = DISPLAY_NAMES.get(name, name)
        extra_sources[display] = (w, a, p)

    try:
        # Every reference frequency must lie within the simulated ones (no extrapolation).
        sim_amp_interp = interp_covered(ref_omega, sim_omega, sim_amp, f"{primary_key} reference frequencies")
        src_interp_by_name = {name: interp_covered(w, sim_omega, sim_amp, f"{name} reference frequencies")
                              for name, (w, _, _) in ref_sources.items()}
    except ComparisonInputError as e:
        verdict.fail(str(e))
        sys.exit(verdict.finish())
    amp_errors = np.abs(sim_amp_interp - ref_amp) / np.maximum(ref_amp, 1e-10)

    max_err = float(np.max(amp_errors))
    mean_err = float(np.mean(amp_errors))

    # PASS up to RAO_TOL_PASS, WARN up to RAO_TOL_WARN, FAIL beyond.
    verdict.compare('max_amp_rel_err', max_err, max_value=RAO_TOL_WARN, warn_max=RAO_TOL_PASS)
    verdict.info('mean_amp_rel_err', mean_err)
    verdict.metrics['n_conditions'] = found_conditions  # count of conditions (int), all required above

    for name, (w, a, _) in ref_sources.items():
        src_interp = src_interp_by_name[name]
        src_err = np.abs(src_interp - a) / np.maximum(a, 1e-10)
        verdict.info(f'{name}_max_rel_err', float(np.max(src_err)))
        verdict.info(f'{name}_mean_rel_err', float(np.mean(src_err)))

    code = verdict.finish()
    print(f"\nSphere RAO sweep: max_rel_err={max_err:.1%}, mean_rel_err={mean_err:.1%} -> {verdict.status}")

    try:
        output_dir.mkdir(parents=True, exist_ok=True)
        create_verification_rao_plot(
            ref_omega, ref_amp, None,
            sim_omega, sim_amp, sim_phase,
            title='Sphere Heave RAO — Multicode Comparison',
            amp_label='Heave RAO (m/m)',
            output_path=str(output_dir / 'sphere_rao_sweep_heave_rao.png'),
            ref_label=DISPLAY_NAMES.get(primary_key, primary_key),
            sim_label='SEA-Stack',
            amp_errors=amp_errors,
            ref_file_path=str(normalized_dir / primary_key / 'heave_rao.txt'),
            test_file_path=str(regression_input_dir),
            extra_sources=extra_sources,
        )
    except Exception as e:
        print(f"Warning: RAO plot not drawn ({e}); the verdict above stands")
    sys.exit(code)


if __name__ == '__main__':
    main()
