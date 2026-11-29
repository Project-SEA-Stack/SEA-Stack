#!/usr/bin/env python3
"""
SEA-Stack Sphere Irregular Waves Eta Consistency Test Comparison

This script validates that spectrum synthesis and tabulated eta (IRF convolution)
produce identical heave using the standardized comparison template.

Usage:
    python compare_sphere_irreg_waves_eta_consistency.py <reference_file> <results_file>
    Note: reference_file is unused for this self-validating test
"""

import sys
import os
from pathlib import Path

sys.path.append(str(Path(__file__).parent.parent / "utilities"))
from compare_template import create_comparison_plot, format_path
from sampled_history import channel_errors, validate_grid
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "utilities"))
from comparison_verdict import Verdict  # noqa: E402

import numpy as np

if __name__ == '__main__':
    """
    Compare spectrum-generated vs eta-imported irregular waves for consistency
    """
    if len(sys.argv) != 3:
        print("Usage: python compare_sphere_irreg_waves_eta_consistency.py <reference_file> <results_file>")
        print("Note: reference_file is unused for this self-validating test")
        sys.exit(1)

    # Reference file is unused - this is a self-validating test
    fname_rst = sys.argv[2]

    if not os.path.exists(fname_rst):
        print(f"ERROR: Results file not found: {fname_rst}")
        sys.exit(1)

    # Show where the plot will be saved
    test_file_path = Path(fname_rst)
    plots_dir = test_file_path.parent / "plots"
    plots_dir.mkdir(parents=True, exist_ok=True)
    print(f"Plot will be saved to: {plots_dir}")

    # Test-specific configuration
    test_name = "Sphere Irreg Waves Eta Consistency"
    y_label = "Heave (m)"
    tolerance = 1e-6

    # Load the results file (columns: time, heave_spectrum, heave_eta, diff)
    # Skip header lines (title + separator)
    long_run = os.environ.get("SEASTACK_LONG_TESTS") in ("1", "true", "TRUE", "ON")
    verdict = Verdict("sphere_irreg_waves_eta_consistency",
                      test_file_path.parent / "sphere_irreg_waves_eta_consistency.status.json")
    try:
        data = np.loadtxt(fname_rst, skiprows=2, ndmin=2)
        # This exporter labels its first post-step displacement t=0.
        validate_grid(data, samples=8000 if long_run else 4000,
                      columns=4, first_time=0.0, interval=0.015)
    except (OSError, ValueError) as error:
        print(error, file=sys.stderr)
        verdict.fail(str(error))
        sys.exit(verdict.finish())
    
    # Extract columns as ref (spectrum) and test (eta) data for comparison
    ref_data = np.column_stack((data[:, 0], data[:, 1]))   # time, spectrum
    test_data = np.column_stack((data[:, 0], data[:, 2]))  # time, eta
    
    print(f"Loaded {len(data)} data points")

    rms, channel_max = channel_errors(data[:, 1], data[:, 2])
    max_diff = np.max(np.abs(data[:, 3]))
    for name, value in (("rms_m", rms), ("channel_max_m", channel_max), ("reported_max_m", max_diff),
                        ("samples", len(data))):
        verdict.info(name, value)
    # The two heave columns are printed to eight decimal places. Keep the
    # unrounded-difference check as well as checking the exported displacements.
    verdict.require(max_diff < tolerance, "reported_max_m < 1e-6")
    verdict.require(channel_max <= tolerance + 1e-8, "channel_max_m <= 1e-6 + 1e-8")
    code = verdict.finish()
    print(f"Max difference: {max_diff:.2e}, tolerance: {tolerance:.2e}")
    try:
        create_comparison_plot(
            ref_data, test_data, test_name, plots_dir,
            ref_file_path=format_path(fname_rst),
            test_file_path=format_path(fname_rst),
            y_label=y_label, rms=rms
        )
    except Exception as error:
        print(f"Warning: comparison plot not drawn ({error}); the verdict above stands")
    sys.exit(code)
