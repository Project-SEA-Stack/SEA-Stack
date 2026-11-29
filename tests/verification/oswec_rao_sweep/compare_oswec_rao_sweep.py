#!/usr/bin/env python3
"""
OSWEC RAO Sweep Verification -- extract pitch RAO from SEA-Stack regular-wave
results and compare against WEC-Sim reference data.

All N_CONDITIONS histories and the WEC-Sim RAO table are required; a missing,
empty or invalid one is a FAIL. The RAO is extracted from the last half of
each history (rao_extraction.extract_rao), after checking that the history
covers the simulated duration its generator was configured for:
test_oswec_reg_waves.cpp:75-77, 160-166 steps dt = 0.03 s while
t < GetSimDuration(1000, 1000) - dt/2 and records each step.

Usage (called automatically by CTest):
    python compare_oswec_rao_sweep.py <normalized_dir> <regression_input_dir> <verification_output_dir>

    normalized_dir:         data/verification/oswec_rao_sweep/normalized
    regression_input_dir:  directory containing results_oswec_reg_waves_N.txt (where to read from)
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

N_CONDITIONS = 16

RAO_TOL_PASS = 0.15
RAO_TOL_WARN = 0.30

TIME_STEP = 0.03  # s, test_oswec_reg_waves.cpp:75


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


def main():
    if len(sys.argv) != 4:
        print(f"Usage: {sys.argv[0]} <normalized_dir> <regression_input_dir> <verification_output_dir>")
        sys.exit(1)

    normalized_dir = Path(sys.argv[1])
    regression_input_dir = Path(sys.argv[2])  # Where to read regression test outputs from
    verification_output_dir = Path(sys.argv[3])  # Where to write verification outputs
    output_dir = verification_output_dir / "plots"
    verdict = Verdict("oswec_rao_sweep", verification_output_dir / "oswec_rao_sweep.status.json")
    duration = sim_duration(1000.0, 1000.0)  # test_oswec_reg_waves.cpp:77

    sim_omegas, sim_amps, sim_phases = [], [], []
    found_conditions = 0

    for n in range(1, N_CONDITIONS + 1):
        result_file = regression_input_dir / f"results_oswec_reg_waves_{n}.txt"
        try:
            require_file(result_file, f"condition {n} result")
            wave_amp, omega = parse_result_header(result_file)
            if not all(x is not None and np.isfinite(x) and x > 0 for x in (wave_amp, omega)):
                raise ComparisonInputError(f"condition {n}: could not parse wave amplitude and omega from the header")
            time, pitch = load_result_timeseries(result_file)
            require_run_duration(time, duration, f"condition {n} result")
            result = extract_rao(time, pitch, omega, wave_amp)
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

    ref_file = normalized_dir / 'wecsim' / 'pitch_rao.txt'
    try:
        meta, data = load_standard(require_file(ref_file, "WEC-Sim reference"))
        data = np.atleast_2d(data)
        if data.size == 0 or data.shape[1] < 2:
            raise ComparisonInputError(f"WEC-Sim reference: empty RAO table {ref_file}")
        if not np.isfinite(data[:, :2]).all():
            raise ComparisonInputError(f"WEC-Sim reference: non-finite value in {ref_file}")
    except (ComparisonInputError, ValueError) as e:
        verdict.fail(str(e))
        sys.exit(verdict.finish())

    ref_omega = data[:, 0]
    ref_amp = data[:, 1]
    sort_r = np.argsort(ref_omega)
    ref_omega = ref_omega[sort_r]
    ref_amp = ref_amp[sort_r]

    try:
        # The reference frequencies must lie within the simulated ones (no extrapolation).
        sim_amp_interp = interp_covered(ref_omega, sim_omega, sim_amp, "WEC-Sim reference frequencies")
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
    verdict.info('wecsim_max_rel_err', max_err)
    verdict.info('wecsim_mean_rel_err', mean_err)

    code = verdict.finish()
    print(f"\nOSWEC RAO sweep: max_rel_err={max_err:.1%}, mean_rel_err={mean_err:.1%} -> {verdict.status}")

    try:
        output_dir.mkdir(parents=True, exist_ok=True)
        create_verification_rao_plot(
            ref_omega, ref_amp, None,
            sim_omega, sim_amp, sim_phase,
            title='OSWEC Pitch RAO — WEC-Sim Comparison',
            amp_label='Pitch RAO (rad/m)',
            output_path=str(output_dir / 'oswec_rao_sweep_pitch_rao.png'),
            ref_label='WEC-Sim',
            sim_label='SEA-Stack',
            amp_errors=amp_errors,
            ref_file_path=str(ref_file),
            test_file_path=str(regression_input_dir),
        )
    except Exception as e:
        print(f"Warning: RAO plot not drawn ({e}); the verdict above stands")
    sys.exit(code)


if __name__ == '__main__':
    main()
