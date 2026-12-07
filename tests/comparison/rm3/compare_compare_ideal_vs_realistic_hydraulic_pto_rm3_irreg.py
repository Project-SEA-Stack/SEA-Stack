#!/usr/bin/env python3
"""
Comparison analysis: the "v1" (ideal rectifier + make-up) and "realistic"
(chamber bridge, closed circuit) RM3 hydraulic PTO sets on RM3 in irregular
waves. Context only (INFO): no limits, no required comparison, and neither run
is compared with WEC-Sim here.

Reads the CSV output of test_compare_ideal_vs_realistic_hydraulic_pto_rm3_irreg
and produces:
  - Scalar summary metrics of each run (written to status.json as INFO)
  - Overlay time-series plots of the two runs (no difference panel: they are
    different devices)
  - report_section.md: the labels and the table of the numbers, which the
    comparison report prints under the case heading

The two sets are those of demos/rm3/rm3_hydraulic_pto_wecsim_configs.h:
  v1         ideal rectifier + kIdealMakeUp + empty accumulators on the
             WEC-Sim-sized device (--config v1). Not a closed circuit.
  realistic  chamber bridge + kConserveVolume + judgement hardware, generator
             torque T = kp * omega (--config realistic). A different, closed
             device; not validated.

Missing or invalid results and non-finite metrics are a FAIL. Metric values
are not judged.

Each run must cover the declared window [SKIP_TIME, end of run]: the generator
(test_compare_ideal_vs_realistic_hydraulic_pto_rm3_irreg.cpp) steps
dt = 0.01 s while t <= GetSimDuration(60, 120) and records each step.
"""

import sys
from pathlib import Path

sys.path.append(str(Path(__file__).parent.parent / "utilities"))
from compare_template_internal import (
    draw_plots,
    status_verdict,
    step_loop_window,
)
from comparison_verdict import ComparisonInputError, history, require_file, sim_duration

import numpy as np

# Import shared plotting helpers for custom plots
sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent / "utilities"))
try:
    from plot_helpers import apply_modern_style, FIGURE_DPI
    HAS_PLOT_HELPERS = True
except ImportError:
    HAS_PLOT_HELPERS = False
    FIGURE_DPI = 150  # Fallback

TEST_NAME = "compare_ideal_vs_realistic_hydraulic_pto_rm3_irreg"

# Same transient skip as compare_linear_vs_hydraulic_pto_rm3_irreg
SKIP_TIME = 45.0
TIME_STEP = 0.01  # s, test_compare_ideal_vs_realistic_hydraulic_pto_rm3_irreg.cpp

COLUMNS = ("rel_disp", "rel_vel", "pto_force", "pto_power", "hp_pressure", "lp_pressure",
           "motor_speed", "gen_torque", "elec_power", "hp_oil_volume", "lp_oil_volume",
           "hp_makeup_volume", "lp_makeup_volume", "makeup_energy", "blocked_volume",
           "chamber_floor_time")

# (key = CSV stem and status.json prefix, plot label, plot colour)
RUNS = (
    ("ideal_v1", "v1: ideal rectifier + make-up (not a closed circuit, not physical)", "tab:orange"),
    ("realistic", "realistic: chamber bridge, closed circuit (not validated)", "tab:blue"),
)

METRIC_KEYS = ("mean_absorbed_power_W", "peak_force_N", "rms_disp_m", "rms_vel_m_s", "mean_motor_speed_rad_s",
               "mean_generator_power_W", "mean_hp_pressure_Pa", "mean_lp_pressure_Pa", "hp_makeup_volume_m3",
               "lp_makeup_volume_m3", "makeup_volume_m3", "makeup_energy_J", "blocked_volume_m3",
               "chamber_floor_time_s")


def load_csv(path, what):
    """Load a CSV file with header row (structured array); validate time and COLUMNS."""
    path = require_file(path, what)
    try:
        data = np.genfromtxt(path, delimiter=",", names=True)
    except ValueError as e:
        raise ComparisonInputError(f"{what}: cannot read {path} ({e})") from e
    data = np.atleast_1d(data)
    names = data.dtype.names or ()
    missing = [c for c in ("time",) + COLUMNS if c not in names]
    if missing:
        raise ComparisonInputError(f"{what}: {path} has no column(s) {missing}")
    history(data["time"], np.column_stack([data[c] for c in COLUMNS]), what)
    return data


def compute_scalar_metrics(run, skip_time):
    """Summary scalars of one run: window statistics (t >= skip_time) and the
    whole-run cumulative limit actions at the last record."""
    mask = run["time"] >= skip_time
    m = {}
    m["mean_absorbed_power_W"] = float(np.mean(run["pto_power"][mask]))
    m["peak_force_N"] = float(np.max(np.abs(run["pto_force"][mask])))
    m["rms_disp_m"] = float(np.sqrt(np.mean(run["rel_disp"][mask] ** 2)))
    m["rms_vel_m_s"] = float(np.sqrt(np.mean(run["rel_vel"][mask] ** 2)))
    m["mean_motor_speed_rad_s"] = float(np.mean(run["motor_speed"][mask]))
    m["mean_generator_power_W"] = float(np.mean(run["elec_power"][mask]))
    m["mean_hp_pressure_Pa"] = float(np.mean(run["hp_pressure"][mask]))
    m["mean_lp_pressure_Pa"] = float(np.mean(run["lp_pressure"][mask]))
    # Cumulative since the start of the run (not windowed).
    m["hp_makeup_volume_m3"] = float(run["hp_makeup_volume"][-1])
    m["lp_makeup_volume_m3"] = float(run["lp_makeup_volume"][-1])
    m["makeup_volume_m3"] = m["hp_makeup_volume_m3"] + m["lp_makeup_volume_m3"]
    m["makeup_energy_J"] = float(run["makeup_energy"][-1])
    m["blocked_volume_m3"] = float(run["blocked_volume"][-1])
    m["chamber_floor_time_s"] = float(run["chamber_floor_time"][-1])
    return m


def _style(ax):
    if HAS_PLOT_HELPERS:
        apply_modern_style(ax)
    else:
        ax.grid(True, alpha=0.3)


def make_plots(runs, output_dir):
    """Overlay plots of the two runs. The time axis is the whole run; the
    statistics of the table start at SKIP_TIME (dotted line)."""
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return

    plot_dir = output_dir / "plots"
    plot_dir.mkdir(parents=True, exist_ok=True)
    subtitle = "(different devices: v1 is not physical, realistic is not validated)"

    def overlay(column, scale, y_label, title, stem):
        fig, ax = plt.subplots(figsize=(12, 4.5))
        for key, label, colour in RUNS:
            ax.plot(runs[key]["time"], runs[key][column] / scale, label=label, color=colour, linewidth=0.9)
        ax.axvline(SKIP_TIME, color="gray", linestyle=":", alpha=0.6)
        ax.set_xlabel("Time (s)")
        ax.set_ylabel(y_label)
        ax.set_title(f"{title}\n{subtitle}", fontsize=10)
        ax.legend(fontsize=8, loc="best")
        _style(ax)
        plt.tight_layout()
        plt.savefig(str(plot_dir / f"{stem}.png"), dpi=FIGURE_DPI)
        plt.close()

    overlay("pto_force", 1e3, "PTO force (kN)", "Ideal (v1) vs realistic: PTO force",
            "ideal_vs_realistic_pto_force")
    overlay("pto_power", 1e3, "Instantaneous PTO power, -F v (kW)", "Ideal (v1) vs realistic: PTO power",
            "ideal_vs_realistic_pto_power")
    overlay("rel_disp", 1.0, "Relative displacement (m)", "Ideal (v1) vs realistic: relative displacement",
            "ideal_vs_realistic_relative_displacement")
    overlay("rel_vel", 1.0, "Relative velocity (m/s)", "Ideal (v1) vs realistic: relative velocity",
            "ideal_vs_realistic_relative_velocity")
    overlay("motor_speed", 1.0, "Motor speed (rad/s)", "Ideal (v1) vs realistic: motor speed",
            "ideal_vs_realistic_motor_speed")

    # HP / LP pressures: one panel per run (the devices have different pressure levels).
    fig, axes = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
    for ax, (key, label, colour) in zip(axes, RUNS):
        ax.plot(runs[key]["time"], runs[key]["hp_pressure"] / 1e6, label="HP pressure", color=colour, linewidth=0.9)
        ax.plot(runs[key]["time"], runs[key]["lp_pressure"] / 1e6, label="LP pressure", color="gray", linewidth=0.9)
        ax.axvline(SKIP_TIME, color="gray", linestyle=":", alpha=0.6)
        ax.set_ylabel("Pressure (MPa)")
        ax.set_title(label, fontsize=9)
        ax.legend(fontsize=8, loc="best")
        _style(ax)
    axes[-1].set_xlabel("Time (s)")
    fig.suptitle(f"Ideal (v1) vs realistic: HP and LP accumulator pressures\n{subtitle}", fontsize=10)
    plt.tight_layout()
    plt.savefig(str(plot_dir / "ideal_vs_realistic_pressures.png"), dpi=FIGURE_DPI)
    plt.close()

    # Limit actions, cumulative since the start of the run.
    fig, axes = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
    ax = axes[0]
    for key, label, colour in RUNS:
        total = runs[key]["hp_makeup_volume"] + runs[key]["lp_makeup_volume"]
        ax.plot(runs[key]["time"], total, label=label, color=colour, linewidth=1.0)
    ax.set_ylabel("Net make-up oil (m$^3$)")
    ax.set_title("Oil added (+) or removed (-) at the accumulator bounds, HP + LP, cumulative (kIdealMakeUp only)",
                 fontsize=9)
    ax.legend(fontsize=8, loc="best")
    _style(ax)
    ax = axes[1]
    for key, label, colour in RUNS:
        ax.plot(runs[key]["time"], runs[key]["blocked_volume"], label=label, color=colour, linewidth=1.0)
    ax.set_ylabel("Blocked volume (m$^3$)")
    ax.set_xlabel("Time (s)")
    ax.set_title("Flow volume not delivered because of an accumulator bound, cumulative (kConserveVolume only)",
                 fontsize=9)
    ax.legend(fontsize=8, loc="best")
    _style(ax)
    fig.suptitle(f"Ideal (v1) vs realistic: accumulator limit actions\n{subtitle}", fontsize=10)
    plt.tight_layout()
    plt.savefig(str(plot_dir / "ideal_vs_realistic_limit_actions.png"), dpi=FIGURE_DPI)
    plt.close()


def _g(value, digits=4):
    return f"{value:.{digits}g}"


def report_section(metrics, duration):
    """Markdown printed by the comparison report under the case heading: the
    labels, and the table of the numbers of `metrics` (nothing else)."""
    v = {k: metrics[f"ideal_v1_{k}"] for k in METRIC_KEYS}
    r = {k: metrics[f"realistic_{k}"] for k in METRIC_KEYS}
    rows = [
        ("Mean absorbed power, -F v [kW]", v["mean_absorbed_power_W"] / 1e3, r["mean_absorbed_power_W"] / 1e3),
        ("Peak PTO force [kN]", v["peak_force_N"] / 1e3, r["peak_force_N"] / 1e3),
        ("RMS relative displacement [m]", v["rms_disp_m"], r["rms_disp_m"]),
        ("RMS relative velocity [m/s]", v["rms_vel_m_s"], r["rms_vel_m_s"]),
        ("Mean motor speed [rad/s]", v["mean_motor_speed_rad_s"], r["mean_motor_speed_rad_s"]),
        ("Mean generator power, T omega [kW]", v["mean_generator_power_W"] / 1e3,
         r["mean_generator_power_W"] / 1e3),
        ("Mean HP pressure [MPa]", v["mean_hp_pressure_Pa"] / 1e6, r["mean_hp_pressure_Pa"] / 1e6),
        ("Mean LP pressure [MPa]", v["mean_lp_pressure_Pa"] / 1e6, r["mean_lp_pressure_Pa"] / 1e6),
    ]
    cumulative = [
        ("Net make-up oil, HP + LP [m^3]", v["makeup_volume_m3"], r["makeup_volume_m3"]),
        ("Make-up energy, sum of p dV [MJ]", v["makeup_energy_J"] / 1e6, r["makeup_energy_J"] / 1e6),
        ("Blocked volume [m^3]", v["blocked_volume_m3"], r["blocked_volume_m3"]),
        ("Time with a chamber pressure held at zero [s]", v["chamber_floor_time_s"], r["chamber_floor_time_s"]),
    ]
    lines = [
        "**Context only, not a pass/fail comparison.** The two runs below are different devices in the same RM3 "
        "irregular sea state (JONSWAP Hs 2.5 m, Tp 8 s; the wave, bodies and step of case "
        f"`compare_linear_vs_hydraulic_pto_rm3_irreg`; {duration:g} s). There are no limits and no required comparison, and neither run is compared "
        "with WEC-Sim here. The WEC-Sim comparison is the verification case `rm3_hydraulic_pto_wecsim`.",
        "",
        "- **v1** (`--config v1`): ideal rectifier, ideal make-up (`kIdealMakeUp`) and empty accumulators on the "
        "WEC-Sim-sized device. **It is not a closed circuit: oil is created or removed at the accumulator bounds, "
        "so its numbers are not physical** once a bound is hit.",
        "- **realistic** (`--config realistic`): chamber bridge, `kConserveVolume` and judgement hardware, with "
        "the generator torque T = kp omega. It is a different, closed device, **not validated**, and not expected "
        "to match v1 or WEC-Sim.",
        "- Both sets are those of `demos/rm3/rm3_hydraulic_pto_wecsim_configs.h`; neither is the library default.",
        "",
        f"Statistics are over t >= {SKIP_TIME:g} s. The wave ramps up over the first 40 s and the run is short "
        "(60 s by default, 120 s with SEASTACK_LONG_TESTS), so these are short-window values: the accumulators may "
        "still be charging and they are not steady-state statistics. Make-up, blocked volume and floor time are "
        "cumulative over the whole run. All values are computed from the two result files of this run.",
        "",
        "| Quantity | v1 (not physical) | realistic (not validated) |",
        "|---|---:|---:|",
    ]
    for name, a, b in rows + cumulative:
        lines.append(f"| {name} | {_g(a)} | {_g(b)} |")
    lines.append("")
    return "\n".join(lines)


def main():
    if len(sys.argv) != 2:
        print(f"Usage: {Path(__file__).name} <results_base_path>")
        sys.exit(1)

    base_dir = Path(sys.argv[1])
    output_dir = base_dir
    duration = sim_duration(60.0, 120.0)  # test_compare_ideal_vs_realistic_hydraulic_pto_rm3_irreg.cpp

    verdict = status_verdict(output_dir, TEST_NAME, informational=True)
    runs = {}
    try:
        for key, label, _ in RUNS:
            runs[key] = load_csv(base_dir / f"{key}.csv", f"{key} run")
            step_loop_window(runs[key]["time"], SKIP_TIME, duration, TIME_STEP, f"{key} run")
    except ComparisonInputError as e:
        verdict.fail(str(e))
        sys.exit(verdict.finish())

    print("Loaded " + ", ".join(f"{len(runs[k])} {k} records" for k, _, _ in RUNS) + "\n")

    metrics = {}
    for key, _, _ in RUNS:
        for name, value in compute_scalar_metrics(runs[key], SKIP_TIME).items():
            metrics[f"{key}_{name}"] = value
    for name, value in metrics.items():
        verdict.info(name, value)
    verdict.note("Context only, no limits: v1 (ideal rectifier + make-up, empty accumulators) is not a closed "
                 "circuit and its numbers are not physical; realistic (chamber bridge, closed circuit) is a "
                 "different device and is not validated. Neither is compared with WEC-Sim here.")

    print(f"=== Scalar Summary (t >= {SKIP_TIME:.0f} s; limit actions cumulative) ===")
    for key, label, _ in RUNS:
        print(f"  [{key}] {label}")
        for name in METRIC_KEYS:
            print(f"    {name:28s} {metrics[f'{key}_{name}']:.6g}")

    code = verdict.finish()
    if code == 0:
        (output_dir / "report_section.md").write_text(report_section(metrics, duration), encoding="utf-8")
    draw_plots(lambda: make_plots(runs, output_dir))
    print(f"\nComparison complete. Status and plots written to {output_dir}")
    sys.exit(code)


if __name__ == "__main__":
    main()