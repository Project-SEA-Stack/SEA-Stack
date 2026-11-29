#!/usr/bin/env python3
"""
Simulation time step and end time come from the parsed simulation YAML, one
source for the run, its progress and its results (RM3 regular waves, 2 s):
  - a quoted end_time and time_step are read as written;
  - a UTF-16 simulation file is read as written;
  - keys of the same name in another block have no effect;
  - end_time absent: the headless run stops at the default 40 s, and the
    results record that duration and its source;
  - stops before the first step, naming the file and key: end_time 2,5, a
    list, 0, -1, .inf, and simulation.time_step and integrator.time_step that
    differ; equal steps run.
Every successful case checks the final simulated time, /inputs/simulation/time
@dt and @duration against the run.

Needs numpy and h5py (exit code 77, skipped, if missing). Usage:
    python test_simulation_timing.py --exe <path/to/run_seastack>
"""

from __future__ import annotations

import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

try:
    import h5py
except ImportError as exc:
    print(f"SKIP: {exc}")
    sys.exit(77)

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_runtime_waves import _run_env, prepare  # noqa: E402

failures: list[str] = []


def check(ok: bool, what: str) -> None:
    print(f"  {'PASS' if ok else 'FAIL'}: {what}")
    if not ok:
        failures.append(what)


def run(exe: str, case: Path) -> tuple[int, str]:
    proc = subprocess.run([exe, "--nogui", "--quiet", str(case)], capture_output=True, text=True, encoding="utf-8",
                          errors="replace", env=_run_env(), timeout=900)
    return proc.returncode, proc.stdout + proc.stderr


def simulation_file(case: Path) -> Path:
    return next(case.glob("*.simulation.yaml"))


def edit(case: Path, old: str, new: str) -> None:
    path = simulation_file(case)
    text = path.read_text(encoding="utf-8")
    if old not in text:
        raise RuntimeError(f"{path}: '{old}' not found")
    path.write_text(text.replace(old, new, 1), encoding="utf-8")


def runs(exe: str, case: Path, end: float, dt: float, source: str, what: str) -> None:
    code, out = run(exe, case)
    if code != 0:
        check(False, f"{what}: exit 0 (exit {code})")
        print(out[-1500:])
        return
    h5 = next((case / "outputs").glob("results.*.h5"))
    with h5py.File(h5, "r") as f:
        t = f["results/time/time"][()]
        time = dict(f["inputs/simulation/time"].attrs)
    attr = {k: (v.decode() if isinstance(v, bytes) else v) for k, v in time.items()}
    check(abs(t[-1] - end) <= 1e-9 * max(1.0, end), f"{what}: final time {t[-1]:g} s = {end:g} s")
    check(abs(float(attr.get("dt", -1)) - dt) <= 1e-15, f"{what}: recorded dt {attr.get('dt')} = {dt:g} s")
    check(abs(float(attr.get("duration", -1)) - end) <= 1e-12, f"{what}: recorded duration {attr.get('duration')} = {end:g} s")
    check(str(attr.get("duration_source", "")).startswith(source), f"{what}: duration_source starts with '{source}'")


def stops(exe: str, case: Path, needle: str, what: str) -> None:
    code, out = run(exe, case)
    ok = code == 1 and needle in out and ".simulation.yaml" in out
    check(ok, f"{what}: exit 1 naming the file and \"{needle}\" (exit {code})")
    if not ok:
        print(out[-1500:])


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument("--exe", required=True)
    exe = ap.parse_args().exe
    with tempfile.TemporaryDirectory(prefix="seastack_timing_") as tmp:
        root = Path(tmp)
        new = lambda name: prepare(root, name, "rm3/regular_waves", 2.0)  # noqa: E731

        print("Values read as written")
        runs(exe, new("control"), 2.0, 0.01, "simulation file", "control")
        case = new("quoted")
        edit(case, "end_time: 2.0", 'end_time: "2.0"')
        edit(case, "time_step: 0.01", "time_step: '0.01'")
        runs(exe, case, 2.0, 0.01, "simulation file", "quoted end_time and time_step")
        case = new("utf16")
        path = simulation_file(case)
        path.write_bytes(path.read_text(encoding="utf-8").encode("utf-16"))
        runs(exe, case, 2.0, 0.01, "simulation file", "UTF-16 simulation file")
        case = new("decoy")
        edit(case, "simulation:\n", "decoy:\n  end_time: 9.0\n  time_step: 0.05\n\nsimulation:\n")
        runs(exe, case, 2.0, 0.01, "simulation file", "decoy keys in another block")
        case = new("equal_steps")
        edit(case, "    type: HHT\n", "    type: HHT\n    time_step: 0.01\n")
        runs(exe, case, 2.0, 0.01, "simulation file", "equal simulation and integrator steps")

        print("end_time absent: headless default")
        case = new("absent")
        edit(case, "  end_time: 2.0\n", "")
        runs(exe, case, 40.0, 0.01, "default: headless end time", "end_time absent")

        print("Explicit values that are not a usable time")
        for name, value, needle in (("comma", "2,5", "simulation.end_time"),
                                    ("list", "[2.0]", "not a list"),
                                    ("zero", "0", "greater than 0"),
                                    ("negative", "-1", "greater than 0"),
                                    ("infinite", ".inf", "greater than 0"),
                                    ("text", "two", "is not a number")):
            case = new(f"end_{name}")
            edit(case, "end_time: 2.0", f"end_time: {value}")
            stops(exe, case, needle, f"end_time: {value}")
        for name, value in (("zero", "0"), ("negative", "-0.01"), ("list", "[0.01]"), ("text", "fast"),
                            ("empty", "")):
            case = new(f"step_{name}")
            edit(case, "time_step: 0.01", f"time_step: {value}")
            stops(exe, case, "time_step", f"time_step: {value or '(empty)'}")
        case = new("step_absent_with_integrator")
        edit(case, "  time_step: 0.01\n", "")
        stops(exe, case, "must be given", "time_step absent with an integrator block")
        case = new("conflict")
        edit(case, "    type: HHT\n", "    type: HHT\n    time_step: 0.02\n")
        stops(exe, case, "differ", "simulation.time_step 0.01 and integrator.time_step 0.02")

    if failures:
        print(f"\nFAILED: {len(failures)} check(s)")
        return 1
    print("\nAll timing checks passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
