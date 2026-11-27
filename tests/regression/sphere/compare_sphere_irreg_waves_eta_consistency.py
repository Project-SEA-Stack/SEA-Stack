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
from compare_template import create_comparison_plot, format_path, write_status_file
from sampled_history import channel_errors, validate_grid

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
    try:
        data = np.loadtxt(fname_rst, skiprows=2, ndmin=2)
        # This exporter labels its first post-step displacement t=0.
        validate_grid(data, samples=8000 if long_run else 4000,
                      columns=4, first_time=0.0, interval=0.015)
    except (OSError, ValueError) as error:
        write_status_file(test_file_path.parent, "sphere_irreg_waves_eta_consistency", "FAIL", note=str(error))
        sys.exit(str(error))
    
    # Extract columns as ref (spectrum) and test (eta) data for comparison
    ref_data = np.column_stack((data[:, 0], data[:, 1]))   # time, spectrum
    test_data = np.column_stack((data[:, 0], data[:, 2]))  # time, eta
    
    print(f"Loaded {len(data)} data points")

    # Generate comparison plot using standard template
    rms, channel_max = channel_errors(data[:, 1], data[:, 2])
    create_comparison_plot(
        ref_data, test_data, test_name, plots_dir,
        ref_file_path=format_path(fname_rst),
        test_file_path=format_path(fname_rst),
        y_label=y_label, rms=rms
    )

    # Check pass/fail
    max_diff = np.max(np.abs(data[:, 3]))
    # The two heave columns are printed to eight decimal places. Keep the
    # unrounded-difference check as well as checking the exported displacements.
    passed = max_diff < tolerance and channel_max <= tolerance + 1e-8
    metrics = {"rms_m": rms, "channel_max_m": channel_max, "reported_max_m": max_diff,
               "samples": len(data)}
    
    if passed:
        print(f"TEST PASSED - Max difference: {max_diff:.2e}, Tolerance: {tolerance:.2e}")
        write_status_file(test_file_path.parent, "sphere_irreg_waves_eta_consistency", "PASS", metrics)
    else:
        print(f"TEST FAILED - Max difference: {max_diff:.2e} exceeds tolerance: {tolerance:.2e}")
        write_status_file(test_file_path.parent, "sphere_irreg_waves_eta_consistency", "FAIL", metrics)
    
    sys.exit(0 if passed else 1)
