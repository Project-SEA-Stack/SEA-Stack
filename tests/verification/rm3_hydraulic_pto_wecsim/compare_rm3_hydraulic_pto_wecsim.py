#!/usr/bin/env python3
"""
RM3 hydraulic PTO verification -- compare SEA-Stack (compressible-chamber
bridge, "matched" parameter set) against the WEC-Sim PTO-Sim case
RM3_cHydraulic_PTO.

Two runs of test_rm3_hydraulic_pto_wecsim.cpp are compared:

  open loop  the WEC-Sim relative motion (irregular waves, step 0.01 s) fed
             through the SEA-Stack PTO. Compared on every WEC-Sim sample.
  coupled    RM3 in a regular wave, H 2.5 m, T 8 s, both codes at a step of
             0.005 s. Compared on the stored WEC-Sim samples (every 5th,
             0.025 s apart), which are also samples of the SEA-Stack record.

Comparison window: COMPARISON_WINDOW, from the end of the 100 s wave ramp to
the end of the 400 s runs. Both runs have a fixed duration
(SEASTACK_LONG_TESTS does not change it).

Metrics:
  NRMSE          RMS(SEA-Stack - WEC-Sim) / std(WEC-Sim) over the window, on
                 the WEC-Sim time base, in percent.
  absorbed power mean of -F v over the window; difference in percent of the
                 WEC-Sim value. SEA-Stack coupled run: v is the velocity the
                 PTO force was evaluated with.
  amplitude and  of the relative displacement at the wave frequency, over
  phase          three windows of 12 wave periods; the largest difference.
  limit action   oil added (make-up) or flow blocked at the accumulator
                 limits, and time with a chamber pressure at its floor, must
                 all be zero: agreement with a limit acting is not a match.

Two-tier limits (PASS / WARN / FAIL) are set from the residuals observed when
the case was added; see data/verification/rm3_hydraulic_pto_wecsim/README.md.

Usage (called automatically by CTest):
    python compare_rm3_hydraulic_pto_wecsim.py <normalized_dir> <results_file>
"""

import sys
import os
from pathlib import Path

sys.path.append(os.path.join(os.path.dirname(__file__), '../../regression/utilities'))
from compare_template import create_comparison_plot

import numpy as np

from comparison_verdict import ComparisonInputError, Verdict, align_window, history, require_file

sys.path.append(os.path.join(os.path.dirname(__file__), '../../../data/verification'))
from normalize_utils import load_and_normalize

TEST_NAME = "rm3_hydraulic_pto_wecsim"

COMPARISON_WINDOW = (100.0, 400.0)  # s: after the wave ramp, to the end of the runs
WAVE_PERIOD = 8.0                   # s, coupled run (test_rm3_hydraulic_pto_wecsim.cpp, kWavePeriod)
# Amplitude and phase windows of the coupled run: 12 wave periods each.
HARMONIC_WINDOWS = [(104.0, 200.0), (204.0, 300.0), (304.0, 400.0)]  # s

# Two-tier cross-code limits: (PASS, WARN); FAIL beyond WARN. NRMSE and power
# differences in percent, phase in degrees.
OPEN_LOOP_LIMITS = {
    "pto_force_nrmse_pct":         (1.5, 3.0),
    "hp_pressure_nrmse_pct":       (0.5, 1.0),
    "lp_pressure_nrmse_pct":       (0.5, 1.0),
    "absorbed_power_abs_diff_pct": (1.25, 2.5),
}
COUPLED_LIMITS = {
    "float_heave_nrmse_pct":            (0.25, 0.5),
    "rel_disp_nrmse_pct":               (0.2, 0.4),
    "rel_vel_nrmse_pct":                (0.35, 0.7),
    "pto_force_nrmse_pct":              (0.5, 1.0),
    "hp_pressure_nrmse_pct":            (0.85, 1.7),
    "lp_pressure_nrmse_pct":            (0.7, 1.4),
    "absorbed_power_abs_diff_pct":      (0.55, 1.1),
    "rel_disp_amplitude_abs_diff_pct":  (0.2, 0.4),
    "rel_disp_phase_abs_diff_deg":      (0.2, 0.4),
}

OPEN_LOOP_REF_UNITS = "s, m, m/s, N, Pa, Pa"
COUPLED_REF_UNITS = "s, m, m, m/s, N, Pa, Pa"
OPEN_LOOP_REF_COLUMNS = ["rel_disp", "rel_vel", "pto_force", "hp_pressure", "lp_pressure"]
COUPLED_REF_COLUMNS = ["float_heave", "rel_disp", "rel_vel", "pto_force", "hp_pressure", "lp_pressure"]
OPEN_LOOP_RESULT_COLUMNS = ["rel_vel", "pto_force", "hp_pressure", "lp_pressure",
                            "makeup_volume", "blocked_volume", "chamber_floor_time"]
COUPLED_RESULT_COLUMNS = ["float_heave", "rel_disp", "rel_vel", "piston_vel", "pto_force", "hp_pressure",
                          "lp_pressure", "makeup_volume", "blocked_volume", "chamber_floor_time"]


def load_reference(path, units, columns, what):
    """Time and named columns of one normalized WEC-Sim file."""
    t, cols, meta = load_and_normalize(require_file(path, what))
    if meta['units'] != units or cols.shape[1] != len(columns):
        raise ComparisonInputError(f"{what}: unexpected units or columns in {path}")
    t, cols = history(t, cols, what)
    return t, {name: cols[:, i] for i, name in enumerate(columns)}


def load_result(path, columns, what):
    """Time and named columns of one SEA-Stack result file (one header line)."""
    require_file(path, what)
    try:
        data = np.loadtxt(path, skiprows=1, ndmin=2)
    except ValueError as e:
        raise ComparisonInputError(f"{what}: cannot read {path} ({e})") from e
    if data.shape[1] != len(columns) + 1:
        raise ComparisonInputError(f"{what}: expected {len(columns) + 1} columns in {path}")
    t, cols = history(data[:, 0], data[:, 1:], what)
    return t, {name: cols[:, i] for i, name in enumerate(columns)}


def nrmse_pct(ref, test):
    """RMS(test - ref) / std(ref), in percent."""
    spread = float(np.std(ref))
    if not spread > 0.0:
        raise ComparisonInputError("the reference signal is constant over the window")
    return 100.0 * float(np.sqrt(np.mean((test - ref) ** 2))) / spread


def harmonic(time, signal, period, start, stop):
    """Complex amplitude X of signal ~ Re(X exp(i omega t)) over (start, stop], mean removed."""
    omega = 2.0 * np.pi / period
    inside = (time > start + 1e-9) & (time <= stop + 1e-9)
    if not inside.any():
        raise ComparisonInputError(f"no samples in the window {start:g}-{stop:g} s")
    values = signal[inside] - signal[inside].mean()
    return 2.0 * np.mean(values * np.exp(-1j * omega * time[inside]))


class Case:
    """One run: aligns named signals on the WEC-Sim time base and records the gated metrics."""

    def __init__(self, verdict, key, label, limits, t_ref, ref, t_test, test):
        self.verdict, self.key, self.label, self.limits = verdict, key, label, limits
        self.t_ref, self.ref, self.t_test, self.test = t_ref, ref, t_test, test
        self.plots = []  # (title, y label, reference (t, y), SEA-Stack (t, y))

    def aligned(self, ref_signal, test_signal, what):
        return align_window(self.t_ref, ref_signal, self.t_test, test_signal, COMPARISON_WINDOW,
                            f"{self.label}, {what}")

    def gate(self, name, value, unit, signed=None):
        """Record `value` against its (PASS, WARN) limits; FAIL beyond WARN."""
        tol_pass, tol_warn = self.limits[name]
        self.verdict.compare(f"{self.key}.{name}", value, max_value=tol_warn, warn_max=tol_pass)
        status = "PASS" if value <= tol_pass else "WARN" if value <= tol_warn else "FAIL"
        shown = f"{value:.3f}" if signed is None else f"{signed:+.3f}"
        print(f"  {self.label}: {name} = {shown} {unit} (pass {tol_pass:g} / warn {tol_warn:g}) -> {status}")

    def nrmse(self, name, title, y_label):
        t, ref, test = self.aligned(self.ref[name], self.test[name], title)
        self.gate(f"{name}_nrmse_pct", nrmse_pct(ref, test), "%")
        self.plots.append((title, y_label, np.column_stack([t, ref]), np.column_stack([t, test])))

    def absorbed_power(self, test_velocity):
        """Mean of -F v over the window [W] in both codes, and the gated difference."""
        t, ref, test = self.aligned(-self.ref["pto_force"] * self.ref["rel_vel"],
                                    -self.test["pto_force"] * self.test[test_velocity], "absorbed power")
        p_ref, p_test = float(np.mean(ref)), float(np.mean(test))
        if not p_ref > 0.0:
            raise ComparisonInputError(f"{self.label}: the WEC-Sim mean absorbed power is not positive")
        diff = 100.0 * (p_test - p_ref) / p_ref
        self.verdict.info(f"{self.key}.absorbed_power_wecsim_kW", p_ref / 1e3)
        self.verdict.info(f"{self.key}.absorbed_power_seastack_kW", p_test / 1e3)
        self.verdict.info(f"{self.key}.absorbed_power_diff_pct", diff)
        print(f"  {self.label}: mean absorbed power SEA-Stack {p_test / 1e3:.3f} kW, WEC-Sim {p_ref / 1e3:.3f} kW")
        self.gate("absorbed_power_abs_diff_pct", abs(diff), "%", signed=diff)

    def no_limit_action(self):
        """Whole-run make-up volume, blocked volume and chamber floor time must be zero."""
        totals = {name: float(self.test[name][-1]) for name in ("makeup_volume", "blocked_volume",
                                                                "chamber_floor_time")}
        for name, value in totals.items():
            self.verdict.info(f"{self.key}.{name}", value)
        ok = self.verdict.require(all(value == 0.0 for value in totals.values()), f"{self.key}.no_limit_action")
        print(f"  {self.label}: make-up {totals['makeup_volume']:g} m^3, blocked {totals['blocked_volume']:g} m^3, "
              f"chamber floor time {totals['chamber_floor_time']:g} s -> {'PASS' if ok else 'FAIL'}")


def compare_open_loop(verdict, normalized_dir, results_file):
    ref_file = normalized_dir / "wecsim" / "open_loop_irregular.txt"
    test_file = results_file.parent / (results_file.stem + "_open_loop.txt")
    t_ref, ref = load_reference(ref_file, OPEN_LOOP_REF_UNITS, OPEN_LOOP_REF_COLUMNS, "WEC-Sim open-loop reference")
    t_test, test = load_result(test_file, OPEN_LOOP_RESULT_COLUMNS, "SEA-Stack open-loop result")
    print(f"Open loop: WEC-Sim {len(t_ref)} samples, SEA-Stack {len(t_test)} samples")
    case = Case(verdict, "open_loop", "open loop", OPEN_LOOP_LIMITS, t_ref, ref, t_test, test)
    case.nrmse("pto_force", "Open Loop PTO Force", "PTO force (N)")
    case.nrmse("hp_pressure", "Open Loop HP Pressure", "HP accumulator pressure (Pa)")
    case.nrmse("lp_pressure", "Open Loop LP Pressure", "LP accumulator pressure (Pa)")
    case.absorbed_power("rel_vel")
    case.no_limit_action()
    return case, ref_file.name, test_file.name


def compare_coupled(verdict, normalized_dir, results_file):
    ref_file = normalized_dir / "wecsim" / "coupled_regular.txt"
    t_ref, ref = load_reference(ref_file, COUPLED_REF_UNITS, COUPLED_REF_COLUMNS, "WEC-Sim coupled reference")
    t_test, test = load_result(results_file, COUPLED_RESULT_COLUMNS, "SEA-Stack coupled result")
    print(f"Coupled: WEC-Sim {len(t_ref)} samples, SEA-Stack {len(t_test)} samples")
    case = Case(verdict, "coupled", "coupled", COUPLED_LIMITS, t_ref, ref, t_test, test)
    case.nrmse("float_heave", "Coupled Float Heave", "Float heave (m)")
    case.nrmse("rel_disp", "Coupled Relative Displacement", "Relative displacement (m)")
    case.nrmse("rel_vel", "Coupled Relative Velocity", "Relative velocity (m/s)")
    case.nrmse("pto_force", "Coupled PTO Force", "PTO force (N)")
    case.nrmse("hp_pressure", "Coupled HP Pressure", "HP accumulator pressure (Pa)")
    case.nrmse("lp_pressure", "Coupled LP Pressure", "LP accumulator pressure (Pa)")
    case.absorbed_power("piston_vel")

    # Amplitude and phase of the relative displacement at the wave frequency.
    t, ref_x, test_x = case.aligned(ref["rel_disp"], test["rel_disp"], "relative displacement")
    amp_diffs, phase_diffs = [], []
    for start, stop in HARMONIC_WINDOWS:
        x_ref = harmonic(t, ref_x, WAVE_PERIOD, start, stop)
        x_test = harmonic(t, test_x, WAVE_PERIOD, start, stop)
        if not abs(x_ref) > 0.0:
            raise ComparisonInputError(f"coupled: no WEC-Sim response at the wave frequency in {start:g}-{stop:g} s")
        amp_diffs.append(100.0 * (abs(x_test) - abs(x_ref)) / abs(x_ref))
        phase_diffs.append(float((np.degrees(np.angle(x_test) - np.angle(x_ref)) + 180.0) % 360.0 - 180.0))
        print(f"  coupled: relative displacement, {start:g}-{stop:g} s: amplitude WEC-Sim {abs(x_ref):.4f} m, "
              f"SEA-Stack {abs(x_test):.4f} m ({amp_diffs[-1]:+.3f} %), phase {phase_diffs[-1]:+.3f} deg")
    case.gate("rel_disp_amplitude_abs_diff_pct", max(abs(d) for d in amp_diffs), "%")
    case.gate("rel_disp_phase_abs_diff_deg", max(abs(d) for d in phase_diffs), "deg")
    case.no_limit_action()
    return case, ref_file.name, results_file.name


# Plots shown in the verification report; the others get the '_overlay' suffix.
REPORT_PLOTS = {"Open Loop PTO Force", "Open Loop HP Pressure", "Coupled Relative Displacement",
                "Coupled PTO Force", "Coupled HP Pressure"}


def main():
    if len(sys.argv) != 3:
        print(f"Usage: {sys.argv[0]} <normalized_dir> <results_file>")
        sys.exit(1)

    normalized_dir = Path(sys.argv[1])
    results_file = Path(sys.argv[2])
    verdict = Verdict(TEST_NAME, results_file.parent / f"{TEST_NAME}.status.json")

    cases = []
    for compare in (compare_open_loop, compare_coupled):
        try:
            cases.append(compare(verdict, normalized_dir, results_file))
        except ComparisonInputError as e:
            verdict.fail(str(e))
    code = verdict.finish()

    try:
        plots_dir = results_file.parent / "plots"
        plots_dir.mkdir(parents=True, exist_ok=True)
        for stale in plots_dir.glob("*.png"):
            stale.unlink()
        for case, ref_name, test_name in cases:
            for title, y_label, ref_data, test_data in case.plots:
                create_comparison_plot(
                    ref_data, test_data,
                    test_name=f"RM3 Hydraulic PTO Verification - {title}",
                    output_dir=str(plots_dir),
                    ref_file_path=ref_name,
                    test_file_path=test_name,
                    y_label=y_label,
                    output_suffix='comparison' if title in REPORT_PLOTS else 'overlay',
                    ref_label="WEC-Sim",
                )
    except Exception as e:
        print(f"Warning: comparison plot generation failed ({e}); the verdict above stands")

    print(f"\n=== RM3 HYDRAULIC PTO WEC-SIM VERIFICATION: {verdict.status} ===")
    sys.exit(code)


if __name__ == '__main__':
    main()
