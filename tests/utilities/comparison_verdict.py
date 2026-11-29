"""One verdict rule for every comparison in the test suites.

A comparison script records what it compared and calls ``Verdict.finish()``,
which writes the status file and returns the process exit code. The verdict
is decided here, not by the script:

  FAIL  a required input, reference, result, signal or setup is missing; a
        history is empty, non-finite or not increasing in time; a metric is
        not finite; a required comparison exceeds its limit; or no required
        comparison was executed (unless the test is declared informational).
  WARN  every required comparison is within its limit, and at least one
        exceeds its warning limit.
  PASS  at least one required comparison executed, and all are within limits.
  INFO  an informational test (no required comparisons) with valid inputs.

The exit code is 1 for FAIL and 0 otherwise. The status file is written
before any plot is drawn, so a plotting problem cannot change or hide it.

Alignment rules (``align_window``): a scientific comparison that compares two
histories over a time window declares the window, and both histories must
cover it. Deterministic regression comparisons do not resample at all; they
use ``sampled_history.validate_same_times`` or ``validate_grid``.

Needs only NumPy.
"""

from __future__ import annotations

import json
import math
import os
import tempfile
from datetime import datetime
from pathlib import Path

import numpy as np


class ComparisonInputError(ValueError):
    """A required input is missing or unusable; the comparison cannot be made."""


def require_file(path, what: str) -> Path:
    """Return `path` if it is an existing file; otherwise raise ComparisonInputError."""
    p = Path(path)
    if not p.is_file():
        raise ComparisonInputError(f"{what} not found: {p}")
    return p


def history(times, values, what: str):
    """Validate one history: same length, non-empty, finite, strictly increasing time.

    Returns (times, values) as float arrays; `values` may have several columns.
    """
    t = np.asarray(times, dtype=float).reshape(-1)
    y = np.asarray(values, dtype=float)
    if t.size == 0:
        raise ComparisonInputError(f"{what}: empty history")
    if y.shape[0] != t.size:
        raise ComparisonInputError(f"{what}: {t.size} times but {y.shape[0]} values")
    if not np.isfinite(t).all() or not np.isfinite(y).all():
        raise ComparisonInputError(f"{what}: non-finite time or value")
    if t.size > 1 and not (np.diff(t) > 0).all():
        raise ComparisonInputError(f"{what}: time is not strictly increasing")
    return t, y


def sim_duration(short_duration: float, long_duration: float) -> float:
    """Duration [s] a test generator simulates: the Python twin of
    seastack::chrono::GetSimDuration (adapters/chrono/src/helper.cpp)."""
    return long_duration if os.environ.get("SEASTACK_LONG_TESTS") in ("1", "true", "TRUE", "ON") else short_duration


def _covers(t, start: float, stop: float) -> bool:
    tol = 8 * np.finfo(float).eps * max(1.0, abs(start), abs(stop))
    return t[0] <= start + tol and t[-1] >= stop - tol


def require_coverage(times, window, what: str, tolerance: float = 0.0) -> None:
    """Raise ComparisonInputError unless `times` covers the declared `window` (start, stop) [s].

    `tolerance` [s] allows for the generator's last sample falling within one
    time step of the declared end (e.g. a loop that stops at t < end - dt/2).
    """
    t = np.asarray(times, dtype=float).reshape(-1)
    start, stop = float(window[0]), float(window[1])
    if t.size == 0 or not np.isfinite(t).all():
        raise ComparisonInputError(f"{what}: empty or non-finite time history")
    if not (t[0] <= start + tolerance and t[-1] >= stop - tolerance) and not _covers(t, start, stop):
        raise ComparisonInputError(
            f"{what}: the history covers {t[0]:g}-{t[-1]:g} s, not the declared window {start:g}-{stop:g} s")


def align_window(t_ref, y_ref, t_test, y_test, window, what: str, grid=None):
    """Values of two histories on common times within `window`.

    `window` = (start, stop) in seconds, declared by the case. Both histories
    must cover it; otherwise ComparisonInputError.

    Without `grid`, the times are the reference's samples in the window: when
    the test history has the same samples (times equal within rounding) they
    are used as they are, otherwise the test history is interpolated linearly
    onto them. With `grid` (increasing times [s] inside the window, e.g. a
    uniform grid the comparison declares), both histories are interpolated
    linearly onto it (numpy.interp: exact where a grid time equals a sample
    time). Returns (t, ref, test).
    """
    start, stop = float(window[0]), float(window[1])
    if not (math.isfinite(start) and math.isfinite(stop) and stop > start):
        raise ComparisonInputError(f"{what}: invalid comparison window {window}")
    t_ref, y_ref = history(t_ref, y_ref, f"{what} (reference)")
    t_test, y_test = history(t_test, y_test, f"{what} (result)")
    for t, name in ((t_ref, "reference"), (t_test, "result")):
        if not _covers(t, start, stop):
            raise ComparisonInputError(
                f"{what}: the {name} covers {t[0]:g}-{t[-1]:g} s, not the comparison window {start:g}-{stop:g} s")
    tol = 8 * np.finfo(float).eps * max(1.0, abs(start), abs(stop))

    def interp(t_new, t, y):
        if y.ndim == 1:
            return np.interp(t_new, t, y)
        return np.column_stack([np.interp(t_new, t, y[:, j]) for j in range(y.shape[1])])

    if grid is not None:
        g = np.asarray(grid, dtype=float).reshape(-1)
        if (g.size == 0 or not np.isfinite(g).all() or np.any(np.diff(g) <= 0.0)
                or g[0] < start - tol or g[-1] > stop + tol):
            raise ComparisonInputError(
                f"{what}: the comparison grid is not increasing within the window {start:g}-{stop:g} s")
        return g, interp(g, t_ref, y_ref), interp(g, t_test, y_test)
    in_ref = (t_ref >= start - tol) & (t_ref <= stop + tol)
    in_test = (t_test >= start - tol) & (t_test <= stop + tol)
    t = t_ref[in_ref]
    if in_test.sum() == t.size and np.all(np.abs(t_test[in_test] - t) <= tol):
        return t, y_ref[in_ref], y_test[in_test]
    return t, y_ref[in_ref], interp(t, t_test, y_test)


def interp_covered(x_new, x, y, what: str):
    """Linear interpolation of y(x) at `x_new` (for example an RAO over wave
    frequency), without extrapolation.

    Every `x_new` must lie within the range of `x`, to 1e-6 of the magnitude
    of the nearer end (the precision of tables written with seven significant
    digits); otherwise
    ComparisonInputError (numpy.interp alone would return the end values).
    `x` may be in any order but must not repeat a value.
    """
    x = np.asarray(x, dtype=float).reshape(-1)
    y = np.asarray(y, dtype=float).reshape(-1)
    x_new = np.asarray(x_new, dtype=float).reshape(-1)
    if x.size == 0 or x.size != y.size or x_new.size == 0:
        raise ComparisonInputError(f"{what}: empty or mismatched data for interpolation")
    if not (np.isfinite(x).all() and np.isfinite(y).all() and np.isfinite(x_new).all()):
        raise ComparisonInputError(f"{what}: non-finite value")
    order = np.argsort(x, kind="stable")
    x, y = x[order], y[order]
    if x.size > 1 and not (np.diff(x) > 0).all():
        raise ComparisonInputError(f"{what}: repeated abscissa")
    if x_new.min() < x[0] - 1e-6 * abs(x[0]) or x_new.max() > x[-1] + 1e-6 * abs(x[-1]):
        raise ComparisonInputError(
            f"{what}: {x_new.min():g}-{x_new.max():g} lies outside the simulated range {x[0]:g}-{x[-1]:g} "
            "(not extrapolated)")
    return np.interp(x_new, x, y)


def _finite_number(value) -> bool:
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


class Verdict:
    """Collects the comparisons of one test and decides its status."""

    def __init__(self, test_name: str, status_path, informational: bool = False):
        self.test_name = test_name
        self.status_path = Path(status_path)
        self.informational = informational
        self.metrics: dict = {}
        self.checks: list[dict] = []
        self.errors: list[str] = []
        self.notes: list[str] = []

    # -- recording -------------------------------------------------------------
    def fail(self, reason: str) -> None:
        """A required input or step is missing or unusable."""
        self.errors.append(str(reason))

    def note(self, text: str) -> None:
        self.notes.append(str(text))

    def info(self, name: str, value) -> None:
        """An informational metric; it must be finite (or a bool or string)."""
        if isinstance(value, (bool, str)):
            self.metrics[name] = value
            return
        self.metrics[name] = float(value) if _finite_number(value) else value
        if not _finite_number(value):
            self.errors.append(f"metric {name} is not finite ({value})")

    def compare(self, name: str, value, *, max_value=None, min_value=None, warn_max=None, warn_min=None,
                record: bool = True) -> bool:
        """A required comparison of `value` with its limits. Returns True if within the limits."""
        if record:
            self.metrics[name] = float(value) if _finite_number(value) else value
        check = {"name": name, "value": float(value) if _finite_number(value) else str(value)}
        if not _finite_number(value):
            check.update(status="FAIL", reason="not finite")
            self.checks.append(check)
            return False
        v = float(value)
        ok = (max_value is None or v <= max_value) and (min_value is None or v >= min_value)
        warn = (warn_max is not None and v > warn_max) or (warn_min is not None and v < warn_min)
        check.update({k: lim for k, lim in (("max", max_value), ("min", min_value), ("warn_max", warn_max),
                                            ("warn_min", warn_min)) if lim is not None})
        check["status"] = "FAIL" if not ok else "WARN" if warn else "PASS"
        if not ok:
            check["reason"] = "outside its limit"
        self.checks.append(check)
        return ok

    def require(self, condition: bool, name: str) -> bool:
        """A required pass/fail check without a numeric metric."""
        check = {"name": name, "status": "PASS" if condition else "FAIL"}
        if not condition:
            check["reason"] = "not met"
        self.checks.append(check)
        return bool(condition)

    # -- decision -----------------------------------------------------------------
    @property
    def status(self) -> str:
        if self.errors or any(c["status"] == "FAIL" for c in self.checks):
            return "FAIL"
        if not self.checks:
            return "INFO" if self.informational else "FAIL"
        return "WARN" if any(c["status"] == "WARN" for c in self.checks) else "PASS"

    def finish(self, extra: dict | None = None) -> int:
        """Write the status file, print the verdict and return the exit code."""
        status = self.status
        reasons = list(self.errors)
        if not self.checks and not self.informational and not self.errors:
            reasons.append("no required comparison was executed")
        reasons += [f"{c['name']}: {c['reason']}" for c in self.checks if c["status"] == "FAIL"]
        payload = {"test_name": self.test_name, "status": status, "timestamp": datetime.now().isoformat(),
                   "comparisons": len(self.checks)}
        if self.metrics:
            payload["metrics"] = self.metrics
        payload["checks"] = self.checks
        note = "; ".join(reasons + self.notes)
        if note:
            payload["note"] = note
        if extra:
            payload.update(extra)
        self.status_path.parent.mkdir(parents=True, exist_ok=True)
        fd, temp = tempfile.mkstemp(dir=self.status_path.parent, suffix=".tmp")
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as stream:
                json.dump(payload, stream, indent=2)
            os.replace(temp, self.status_path)
        finally:
            if os.path.exists(temp):
                os.unlink(temp)
        print(f"{status}: {self.test_name} ({len(self.checks)} required comparison(s))" +
              (f" - {note}" if note else ""))
        return 1 if status == "FAIL" else 0
