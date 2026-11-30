#!/usr/bin/env python3
"""
Negative and positive controls of the comparison contract, on synthetic data,
for each comparison family:

  A  deterministic regression on a declared grid (compare_template.run_comparison)
  B  packaged demo runner (run_tests.compare_signals, find_ref)
  C  internal method comparisons on a declared window
     (compare_template_internal.run_internal_comparison, write_comparison_status)
  D  scientific comparisons on a declared window or grid
     (comparison_verdict.align_window, rao_extraction.extract_rao)

A verdict of PASS or WARN needs at least one executed comparison, every
required input, finite non-empty histories with increasing time and finite
metrics. Each control states the verdict it must produce: a truncated or
one-sample history, a non-finite value, a missing reference or result, no
comparison, and a missing or extra signal must FAIL; a matching history must
PASS; a plot failure must not change the verdict.

Needs numpy and matplotlib (exit code 77, skipped, if missing). Chrono-free.
Usage: python test_comparison_contract.py
"""

from __future__ import annotations

import contextlib
import io
import json
import sys
import tempfile
from pathlib import Path

try:
    import numpy as np
    import matplotlib

    matplotlib.use("Agg")
except ImportError as exc:
    print(f"SKIP: {exc}")
    sys.exit(77)

TESTS = Path(__file__).resolve().parents[2]
# Last inserted is searched first: tests/regression/utilities holds the
# compare_template.py and sampled_history.py the regression scripts use.
for sub in ("regression/run_seastack", "verification/utilities", "comparison/utilities", "utilities",
            "regression/utilities"):
    sys.path.insert(0, str(TESTS / sub))

from comparison_verdict import ComparisonInputError, Verdict, align_window, history, interp_covered  # noqa: E402
from sampled_history import HistoryGrid  # noqa: E402
import compare_template  # noqa: E402
import compare_template_internal as cti  # noqa: E402
import run_tests  # noqa: E402
import rao_extraction  # noqa: E402

failures: list[str] = []


def check(ok: bool, what: str) -> None:
    print(f"  {'PASS' if ok else 'FAIL'}: {what}")
    if not ok:
        failures.append(what)


def quiet(fn, *args, **kwargs):
    """Call fn; return (result or SystemExit code, printed text)."""
    out = io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
        try:
            return fn(*args, **kwargs), out.getvalue()
        except SystemExit as stop:
            return ("exit", stop.code), out.getvalue()


def status_of(path: Path) -> str:
    return json.loads(path.read_text(encoding="utf-8"))["status"] if path.is_file() else "none"


# ---------------------------------------------------------------------------- A
def write_table(path: Path, t, y) -> None:
    lines = ["Time(s)  Heave(m)", "--------"] + [f"{a:.6f} {b:.9f}" for a, b in zip(t, y)]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def family_a(root: Path) -> None:
    print("A. Deterministic regression on a declared grid")
    grid = HistoryGrid(interval=0.01, columns=2, short_samples=100, long_samples=100)
    t = 0.01 * np.arange(1, 101)
    y = np.sin(t)
    cases = {
        "matching": (t, y, "PASS"),
        "truncated": (t[:60], y[:60], "FAIL"),
        "one_sample": (t[:1], y[:1], "FAIL"),
        "non_finite": (t, np.where(np.arange(100) == 50, np.nan, y), "FAIL"),
        "shifted_times": (t + 0.005, y, "FAIL"),
        "outside_limit": (t, y + 0.5, "FAIL"),
    }
    for name, (tt, yy, expected) in cases.items():
        d = root / "A" / name
        d.mkdir(parents=True)
        ref, res = d / "reference.txt", d / "result.txt"
        write_table(ref, t, y)
        if name == "non_finite":
            lines = ref.read_text().splitlines()
            lines[2 + 50] = f"{t[50]:.6f} nan"
            res.write_text("\n".join(lines) + "\n")
        else:
            write_table(res, tt, yy)
        quiet(compare_template.run_comparison, str(ref), str(res), test_name=name, y_label="Heave (m)",
              pass_criteria=(1e-4, 0.02), status_name=name, grid=grid)
        check(status_of(d / f"{name}.status.json") == expected, f"A {name}: {expected}")
    d = root / "A" / "missing_result"
    d.mkdir(parents=True)
    write_table(d / "reference.txt", t, y)
    code, _ = quiet(compare_template.run_comparison, str(d / "reference.txt"), str(d / "result.txt"),
                    test_name="missing", y_label="Heave (m)", pass_criteria=(1e-4, 0.02),
                    status_name="missing_result", grid=grid)
    check(status_of(d / "missing_result.status.json") == "FAIL" and code == ("exit", 1), "A missing result: FAIL, exit 1")
    d = root / "A" / "missing_reference"
    d.mkdir(parents=True)
    write_table(d / "result.txt", t, y)
    quiet(compare_template.run_comparison, str(d / "reference.txt"), str(d / "result.txt"),
          test_name="missing", y_label="Heave (m)", pass_criteria=(1e-4, 0.02),
          status_name="missing_reference", grid=grid)
    check(status_of(d / "missing_reference.status.json") == "FAIL", "A missing reference: FAIL")
    # The verdict is written before the plot; a plot failure does not change it.
    d = root / "A" / "plot_failure"
    d.mkdir(parents=True)
    write_table(d / "reference.txt", t, y)
    write_table(d / "result.txt", t, y)
    (d / "plots").write_text("a file where the plot directory would be")
    result, _ = quiet(compare_template.run_comparison, str(d / "reference.txt"), str(d / "result.txt"),
                      test_name="plot_failure", y_label="Heave (m)", pass_criteria=(1e-4, 0.02),
                      status_name="plot_failure", grid=grid)
    check(status_of(d / "plot_failure.status.json") == "PASS" and result[2] is True,
          "A plot failure after the verdict: PASS kept")
    check(_refused(quiet, compare_template.run_comparison, str(d / "reference.txt"), str(d / "result.txt"),
                   test_name="no grid", y_label="Heave (m)"),
          "A without a declared grid and criteria: refused")


def _refused(fn, *args, **kwargs) -> bool:
    try:
        fn(*args, **kwargs)
    except (ValueError, NotImplementedError):
        return True
    return False


# ---------------------------------------------------------------------------- B
def family_b(root: Path) -> None:
    print("B. Packaged demo runner")
    t = 0.01 * np.arange(1, 401)
    y = np.cos(t)
    ref = {"float": (t, y, "Heave (m)"), "plate": (t, 0.5 * y, "Heave (m)")}

    def verdict_for(name, sim):
        v = Verdict(name, root / "B" / f"{name}.status.json")
        try:
            quiet(run_tests.compare_signals, v, sim, ref, run_tests.DEFAULT_TOLERANCE)
        except ComparisonInputError as error:
            v.fail(str(error))
        quiet(v.finish)
        return v.status

    cases = {
        "matching": ({"float": (t, y, "Heave (m)"), "plate": (t, 0.5 * y, "Heave (m)")}, "PASS"),
        "truncated": ({"float": (t[:200], y[:200], "Heave (m)"), "plate": (t, 0.5 * y, "Heave (m)")}, "FAIL"),
        "one_sample": ({"float": (t[:1], y[:1], "Heave (m)"), "plate": (t, 0.5 * y, "Heave (m)")}, "FAIL"),
        "interpolation_needed": ({"float": (t + 0.005, y, "Heave (m)"), "plate": (t, 0.5 * y, "Heave (m)")},
                                 "FAIL"),
        "non_finite": ({"float": (t, np.where(t > 2, np.nan, y), "Heave (m)"), "plate": (t, 0.5 * y, "Heave (m)")},
                       "FAIL"),
        "missing_signal": ({"float": (t, y, "Heave (m)")}, "FAIL"),
        "extra_signal": ({"float": (t, y, "Heave (m)"), "plate": (t, 0.5 * y, "Heave (m)"),
                          "spar": (t, y, "Heave (m)")}, "FAIL"),
        "other_quantity": ({"float": (t, y, "Pitch (rad)"), "plate": (t, 0.5 * y, "Heave (m)")}, "FAIL"),
        "no_signal": ({}, "FAIL"),
        "outside_tolerance": ({"float": (t, 1.1 * y, "Heave (m)"), "plate": (t, 0.5 * y, "Heave (m)")}, "FAIL"),
        # The default limit is 1e-4: a 0.1 % change fails (it passed the 2 % limit of v1.1.0), 0.001 % passes.
        "one_in_a_thousand": ({"float": (t, 1.001 * y, "Heave (m)"), "plate": (t, 0.5 * y, "Heave (m)")}, "FAIL"),
        "one_in_a_hundred_thousand": ({"float": (t, 1.00001 * y, "Heave (m)"), "plate": (t, 0.5 * y, "Heave (m)")},
                                      "PASS"),
    }
    for name, (sim, expected) in cases.items():
        check(verdict_for(name, sim) == expected, f"B {name}: {expected}")
    check(run_tests.DEFAULT_TOLERANCE == 1e-4, "B default tolerance of the packaged runner is 1e-4")
    # Same reference, other shapes: identical single samples, and values whose
    # squares overflow (true RMS-relative error 5%).
    saved = dict(ref)
    for name, r, s in (("one_sample_identical", (t[:1], y[:1]), (t[:1], y[:1])),
                       ("overflow", (t[:3], np.full(3, 1e155)), (t[:3], np.full(3, 1.05e155)))):
        ref.clear()
        ref["float"] = (*r, "Heave (m)")
        check(verdict_for(name, {"float": (*s, "Heave (m)")}) == "FAIL", f"B {name}: FAIL")
    ref.clear()
    ref.update(saved)
    # The RMS ratio at both ends of the double range: 5% for tiny values, 2 for opposite huge values.
    rel = run_tests.rms_relative_error
    check(abs(rel(np.full(3, 1e-200), np.full(3, 1.05e-200)) - 0.05) < 1e-12, "B RMS ratio of tiny values: 5%")
    check(rel(np.full(3, 1e308), np.full(3, -1e308)) == 2.0, "B RMS ratio of opposite huge values: 2")
    check(rel(np.zeros(3), np.zeros(3)) == 0.0, "B RMS ratio of zeros: 0")
    check(rel(np.full(3, 1e-200), np.full(3, 0.01)) > 1e197, "B a tiny nonzero reference is not taken for zero")
    check(rel(np.full(3, 1e-308), np.full(3, 1e100)) == float("inf"), "B a ratio beyond the double range is inf")
    check(rel(np.full(3, 1e-320), np.full(3, 1e-151)) > 1e168, "B a subnormal reference gives a finite ratio")
    check(rel(np.ones(3), np.full(3, 1e170)) > 1e169, "B a huge result against a unit reference")
    check(abs(rel(np.full(4, 0.75), np.array([1.7e308, 0, 0, 0])) / 1.1333333333333334e308 - 1) < 1e-12,
          "B a representable ratio near the top of the range is not inf")
    check(rel(np.array([1e308] + [0.0] * 15), np.array([1e308] + [1e-16] * 15)) > 0.0,
          "B a ratio near the bottom of the range is not rounded to zero early")
    check(9.99e-14 < rel(np.full(3, 1e-150), np.full(3, 1.0000000000001e-150)) < 1.0001e-13,
          "B a small residual of small values is not lost to underflow")

    demos = root / "B" / "demos"
    (demos / "m" / "c" / "expected").mkdir(parents=True)
    old = run_tests.DEMOS_DIR
    run_tests.DEMOS_DIR = demos
    try:
        check(_raises(run_tests.find_ref, "m", "c"), "B no reference file: error (a run is not compared with itself)")
        (demos / "m" / "c" / "expected" / "a.h5").write_bytes(b"")
        (demos / "m" / "c" / "expected" / "b.h5").write_bytes(b"")
        check(_raises(run_tests.find_ref, "m", "c"), "B several reference files and no baseline.h5: error")
        (demos / "m" / "c" / "expected" / "baseline.h5").write_bytes(b"")
        check(run_tests.find_ref("m", "c").name == "baseline.h5", "B baseline.h5 is the reference")
        code, _ = quiet(run_tests.run_case, "no-exe", "m", "c", 0.02, False, True, False, False)
        check(code == 1 and status_of(demos / "m" / "c" / "outputs" / "comparison.status.json") == "FAIL",
              "B missing setup: FAIL, exit 1 (not a skip)")
        # Outputs that cannot be cleared (e.g. a file held open on Windows) must
        # not be read as this run's results.
        (demos / "m" / "c" / "m_c.setup.yaml").write_text("model_file: m.model.yaml\n")
        (demos / "m" / "c" / "outputs").mkdir(exist_ok=True)
        (demos / "m" / "c" / "outputs" / "results.stale.h5").write_bytes(b"")
        rmtree = run_tests.shutil.rmtree
        run_tests.shutil.rmtree = lambda *a, **k: None
        try:
            code, out = quiet(run_tests.run_case, "no-exe", "m", "c", 0.02, False, True, False, False)
        finally:
            run_tests.shutil.rmtree = rmtree
        check(code == 1 and "could not clear" in out, "B outputs that cannot be cleared: FAIL before running")
    finally:
        run_tests.DEMOS_DIR = old


def _raises(fn, *args) -> bool:
    try:
        fn(*args)
    except ComparisonInputError:
        return True
    return False


# ---------------------------------------------------------------------------- C
def family_c(root: Path) -> None:
    print("C. Internal method comparisons on a declared window")
    t = 0.01 * np.arange(1, 1001)
    y = np.sin(0.8 * t)
    window = lambda t_a: (2.0, 10.0)  # noqa: E731

    def run(name, tb, yb, thresholds=(1e-3, 1e-3), write_b=True):
        d = root / "C" / name
        d.mkdir(parents=True)
        np.savetxt(d / "a.txt", np.column_stack([t, y]), header="Time(s) Heave(m)")
        if write_b:
            np.savetxt(d / "b.txt", np.column_stack([tb, yb]), header="Time(s) Heave(m)")
        quiet(cti.run_internal_comparison, d / "a.txt", d / "b.txt", test_name=name, label_a="A", label_b="B",
              y_label="Heave (m)", window=window, thresholds=thresholds)
        return status_of(d / f"{name}.status.json") if (d / f"{name}.status.json").exists() else \
            next((status_of(p) for p in d.glob("*status*.json")), "none")

    check(run("matching", t, y) == "PASS", "C matching: PASS")
    check(run("truncated", t[:500], y[:500]) == "FAIL", "C truncated before the window ends: FAIL")
    check(run("one_sample", t[:1], y[:1]) == "FAIL", "C one sample: FAIL")
    check(run("non_finite", t, np.where(t > 5, np.nan, y)) == "FAIL", "C non-finite value: FAIL")
    check(run("missing_result", t, y, write_b=False) == "FAIL", "C missing result: FAIL")
    check(run("informational", t, y, thresholds=None) == "INFO", "C without thresholds: INFO")
    d = root / "C" / "no_comparison"
    quiet(cti.write_comparison_status, d, "no_comparison", {}, passed=True)
    check(next((status_of(p) for p in d.glob("*.json")), "none") == "FAIL",
          "C passed=True with no comparison executed: FAIL")


# ---------------------------------------------------------------------------- D
def family_d() -> None:
    print("D. Scientific comparisons on a declared window or grid")
    t = 0.02 * np.arange(0, 2001)  # 0-40 s
    y = np.exp(-0.1 * t)
    grid = np.linspace(1.0, 30.0, 500)
    tt, a, b = align_window(t, y, t, y, (1.0, 30.0), "matching", grid=grid)
    check(np.array_equal(tt, grid) and np.allclose(a, b), "D matching histories on a declared grid")
    for name, args in {
        "truncated": (t, y, t[:1000], y[:1000]),
        "one sample": (t, y, t[:1], y[:1]),
        "non-finite": (t, y, t, np.where(t > 5, np.nan, y)),
        "decreasing time": (t, y, t[::-1], y),
    }.items():
        check(_refused_input(align_window, *args, (1.0, 30.0), name, grid=grid), f"D {name}: refused")
    check(_refused_input(align_window, t, y, t, y, (1.0, 30.0), "grid", grid=np.linspace(0.0, 35.0, 10)),
          "D grid outside the declared window: refused")
    check(_refused_input(history, [], [], "empty"), "D empty history: refused")
    w_sim = np.linspace(0.26, 1.57, 16)
    check(np.allclose(interp_covered(w_sim[::-1], w_sim, w_sim ** 2, "RAO"), (w_sim ** 2)[::-1]),
          "D RAO frequencies within the simulated range: interpolated")
    check(_refused_input(interp_covered, np.array([0.05, 1.0, 3.0]), w_sim, w_sim ** 2, "RAO"),
          "D RAO reference frequencies outside the simulated range: refused (no extrapolation)")
    for name, data in {"an empty": np.empty(0), "a non-finite": np.full(400, np.nan)}.items():
        tt = 0.05 * np.arange(data.size)
        check(_refused_value(rao_extraction.extract_rao, tt, data, 1.0, 0.5),
              f"D RAO extraction from {name} history: refused")


def _refused_input(fn, *args, **kwargs) -> bool:
    try:
        fn(*args, **kwargs)
    except ComparisonInputError:
        return True
    return False


def _refused_value(fn, *args, **kwargs) -> bool:
    try:
        fn(*args, **kwargs)
    except ValueError:
        return True
    return False


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="seastack_comparison_contract_") as tmp:
        root = Path(tmp)
        family_a(root)
        family_b(root)
        family_c(root)
        family_d()
    if failures:
        print(f"\nFAILED: {len(failures)} check(s)")
        return 1
    print("\nAll comparison-contract checks passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
