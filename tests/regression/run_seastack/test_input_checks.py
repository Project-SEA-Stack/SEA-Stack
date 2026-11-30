#!/usr/bin/env python3
"""
Input checks that stop run_seastack before the first step, with a positive
control for each, on 1 s copies of the demo cases:
  1. Excitation IRF convolution keeping fewer than two lags (RM3 BEM copy with
     the IRF time grid shifted to start at 0, truncated at 0.1 s); two lags
     (truncated at 0.5 s) run.
  2. Excitation IRF with two headings for one wave_dir entry; the unmodified
     BEM file runs.
  3. A campaign whose hs and tp axes cannot change the template's sea:
     spectral partitions, an imported elevation record and still water; a
     single-spectrum template runs.
  4. A hydro value that is not one complete number (height: 2,5); the shipped
     value runs.
  5. The divergence position limit is a displacement from the starting
     position: RM3 decay runs with max_position below the plate's depth
     (21 m from the origin), and stops with exit 2 when the limit is below
     the float's motion.

Needs numpy and h5py (exit code 77, skipped, if missing). Usage:
    python test_input_checks.py --exe <path/to/run_seastack>
"""

from __future__ import annotations

import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

try:
    import h5py
    import numpy as np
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


def run(exe: str, args: list[str], cwd: Path | None = None) -> tuple[int, str]:
    proc = subprocess.run([exe, "--nogui", "--quiet"] + args, capture_output=True, text=True, encoding="utf-8",
                          errors="replace", env=_run_env(), timeout=900, cwd=cwd)
    return proc.returncode, proc.stdout + proc.stderr


def expect_stop(exe: str, args: list[str], needle: str, what: str, cwd: Path | None = None) -> None:
    code, out = run(exe, args, cwd)
    check(code == 1 and needle in out, f"{what}: exit 1 with \"{needle}\" (exit {code})")
    if code != 1 or needle not in out:
        print(out[-2000:])


def expect_run(exe: str, args: list[str], what: str, cwd: Path | None = None) -> None:
    code, out = run(exe, args, cwd)
    check(code == 0, f"{what}: exit 0 (exit {code})")
    if code != 0:
        print(out[-2000:])


def edit(path: Path, old: str, new: str) -> None:
    text = path.read_text(encoding="utf-8")
    if old not in text:
        raise RuntimeError(f"{path}: '{old}' not found")
    path.write_text(text.replace(old, new, 1), encoding="utf-8")


def edit_irf(h5_path: Path, change) -> None:
    """Apply change(group) to each body's excitation impulse_response_fun group."""
    with h5py.File(h5_path, "r+") as f:
        for body in ("body1", "body2"):
            change(f[f"{body}/hydro_coeffs/excitation/impulse_response_fun"])


def replace(group, name: str, data) -> None:
    del group[name]
    group.create_dataset(name, data=data)


def irregular(root: Path, name: str) -> tuple[Path, Path]:
    """RM3 irregular sea (IRF excitation is the automatic choice) and its BEM copy."""
    case = prepare(root, name, "rm3/irregular_waves", 1.0)
    return case, case.parent / "assets" / "hydroData" / "rm3.h5"


def campaign(case: Path, name: str) -> Path:
    path = case.parent / f"{name}.campaign.yaml"
    path.write_text(f"kind: performance_matrix\ncase: {case.name}/\naxes:\n  hs: [1.5]\n  tp: [8]\n",
                    encoding="utf-8")
    return path


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument("--exe", required=True)
    exe = ap.parse_args().exe
    with tempfile.TemporaryDirectory(prefix="seastack_input_checks_") as tmp:
        root = Path(tmp)

        print("Excitation IRF lags (grid shifted to 0, 0.314, 0.628, ... s)")
        for label, truncation, stops in (("one lag", 0.1, True), ("two lags", 0.5, False)):
            case, h5 = irregular(root, f"irf_{truncation}")
            edit_irf(h5, lambda g: replace(g, "t", g["t"][()] - g["t"][()].ravel()[0]))
            edit(next(case.glob("*.hydro.yaml")), "  radiation:\n",
                 f"  excitation:\n    truncation_time: {truncation}\n  radiation:\n")
            if stops:
                expect_stop(exe, [str(case)], "the convolution needs at least two", label)
            else:
                expect_run(exe, [str(case)], label)

        print("Excitation IRF headings")
        case, h5 = irregular(root, "irf_headings")
        edit_irf(h5, lambda g: replace(g, "f", np.concatenate([g["f"][()]] * 2, axis=1)))
        expect_stop(exe, [str(case)], "2 IRF heading(s) but 1 wave_dir entries", "two IRF headings, one wave_dir")
        case, _ = irregular(root, "irf_unmodified")
        expect_run(exe, [str(case)], "unmodified BEM file")

        print("Campaign axes on templates whose sea they cannot change")
        for case_name, needle in (("5sa/bimodal", "spectral partitions"),
                                  ("rm3/mooring", "imported elevation record"),
                                  ("rm3/decay", "still water")):
            case = prepare(root, "campaign_" + case_name.replace("/", "_"), case_name, 1.0)
            expect_stop(exe, ["--campaign", str(campaign(case, "fixed_sea"))],
                        "The hs and tp axes cannot change the sea", f"{case_name} template ({needle})",
                        cwd=case.parent)
        case = prepare(root, "campaign_single_spectrum", "5sa/spreading", 1.0)
        expect_run(exe, ["--campaign", str(campaign(case, "single_spectrum"))], "single-spectrum template",
                   cwd=case.parent)

        print("Hydro value tokens")
        case = prepare(root, "value_comma", "rm3/regular_waves", 1.0)
        edit(next(case.glob("*.hydro.yaml")), "height: 2.0", "height: 2,5")
        expect_stop(exe, [str(case)], "the value \"2,5\" is not a finite number", "height: 2,5")
        case = prepare(root, "value_shipped", "rm3/regular_waves", 1.0)
        expect_run(exe, [str(case)], "height: 2.0 as shipped")

        print("Divergence position limit (displacement from the starting position)")
        # The plate starts 21 m below the origin and moves far less than 10 m.
        case = prepare(root, "position_limit_far", "rm3/decay", 5.0)
        hydro = next(case.glob("*.hydro.yaml"))
        hydro.write_text(hydro.read_text(encoding="utf-8") + "\n  divergence:\n    max_position: 10.0\n", encoding="utf-8")
        expect_run(exe, [str(case)], "max_position 10 m with a body 21 m from the origin")
        # The float moves more than 1 cm during the decay.
        case = prepare(root, "position_limit_tight", "rm3/decay", 5.0)
        hydro = next(case.glob("*.hydro.yaml"))
        hydro.write_text(hydro.read_text(encoding="utf-8") + "\n  divergence:\n    max_position: 0.01\n", encoding="utf-8")
        code, out = run(exe, [str(case)])
        check(code == 2 and "exceeded max_position" in out and "hydrodynamics.divergence" in out,
              f"max_position 0.01 m: exit 2 naming the limit and where to set it (exit {code})")
        if code != 2:
            print(out[-2000:])

    if failures:
        print(f"\nFAILED: {len(failures)} check(s)")
        return 1
    print("\nAll input checks passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
