#!/usr/bin/env python3
"""
Input provenance in run_seastack results files (/meta/config and
/inputs/simulation/waves), checked against the input files themselves.

On 1 s copies of the demo cases:
  1. /meta/config@digest_algorithm is SHA-256, and every *.sha256 attribute
     (and setup_yaml's sha256) equals hashlib.sha256 of the stored dataset and
     of the source file's bytes; the byte counts agree.
  2. The setup and hydro YAML are embedded, also in a campaign cell;
     hydro_yaml.role starts with "input" for a run and with "template" for a
     campaign cell.
  3. The wave summary: H and T for a regular sea (also for type: Regular);
     Hs, Tp, seed and seed_source for one spectrum (seed omitted -> 42,
     "default"); a not_applicable status for Hs/Tp with partitions and for
     Hs/Tp (or H/T) and the seed with an eta file; never a zero.
  4. A UTF-16 simulation YAML is not stored (HDF5 strings end at NUL); a status
     says so and no digest is written for it.

Needs numpy and h5py (exit code 77, skipped, if missing). Usage:
    python test_results_provenance.py --exe <path/to/run_seastack>
"""

from __future__ import annotations

import argparse
import hashlib
import re
import shutil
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
from test_runtime_waves import _DEMOS, _run_env, prepare  # noqa: E402

failures: list[str] = []


def check(ok: bool, what: str) -> None:
    print(f"  {'PASS' if ok else 'FAIL'}: {what}")
    if not ok:
        failures.append(what)


def run_case(exe: str, case: Path, args: list[str] | None = None, cwd: Path | None = None) -> None:
    cmd = [exe, "--nogui", "--quiet"] + (args or [str(case)])
    proc = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace",
                          env=_run_env(), timeout=1800, cwd=cwd)
    if proc.returncode != 0:
        raise RuntimeError(f"{case}: exit {proc.returncode}\n" + (proc.stdout + proc.stderr)[-3000:])


def edit(path: Path, old: str, new: str) -> None:
    text = path.read_text(encoding="utf-8")
    if old not in text:
        raise RuntimeError(f"{path}: '{old}' not found")
    path.write_text(text.replace(old, new, 1), encoding="utf-8")


def as_bytes(value) -> bytes:
    return value if isinstance(value, bytes) else str(value).encode("utf-8")


def attrs(group) -> dict:
    return {k: (v.decode() if isinstance(v, bytes) else v) for k, v in group.attrs.items()}


def check_config(h5: Path, label: str, role: str, setup: bool = True) -> dict:
    with h5py.File(h5, "r") as f:
        cfg = f["meta/config"]
        a = attrs(cfg)
        check(a.get("digest_algorithm") == "SHA-256", f"{label}: digest_algorithm is SHA-256")
        names = ["model_yaml", "simulation_yaml", "hydro_yaml"] + (["setup_yaml"] if setup else [])
        for name in names:
            prefix = "" if name == "setup_yaml" else name + "."
            if a.get(prefix + "status", "").startswith("not_embedded"):
                continue
            data = as_bytes(cfg[name][()])
            source = Path(a[prefix + "source_path"]).read_bytes()
            check(hashlib.sha256(data).hexdigest() == a[prefix + "sha256"],
                  f"{label}: {name} digest equals SHA-256 of the stored bytes")
            check(data == source, f"{label}: {name} equals the source file bytes")
            check(int(a[prefix + "bytes"]) == len(data), f"{label}: {name} byte count")
        check(str(a.get("hydro_yaml.role", "")).startswith(role), f"{label}: hydro_yaml.role starts with '{role}'")
        return a


def waves(h5: Path) -> dict:
    with h5py.File(h5, "r") as f:
        return attrs(f["inputs/simulation/waves"])


def results(case: Path) -> Path:
    return next((case / "outputs").glob("results.*.h5"))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument("--exe", required=True)
    exe = ap.parse_args().exe
    with tempfile.TemporaryDirectory(prefix="seastack_provenance_") as tmp:
        root = Path(tmp)

        print("Regular sea (shipped: height 2.0, period 8.0)")
        case = prepare(root, "regular", "rm3/regular_waves", 1.0)
        run_case(exe, case)
        check_config(results(case), "regular", "input")
        w = waves(results(case))
        check(w.get("H") == 2.0 and w.get("T") == 8.0, f"regular: H = 2.0, T = 8.0 ({w})")

        print("Mixed-case wave type")
        case = prepare(root, "regular_mixed_case", "rm3/regular_waves", 1.0)
        edit(next(case.glob("*.hydro.yaml")), "type: regular", "type: Regular")
        run_case(exe, case)
        w = waves(results(case))
        check(w.get("H") == 2.0 and w.get("T") == 8.0, f"type Regular: H and T written ({w})")

        print("One spectrum, seed omitted (shipped: Hs 2.0, Tp 8.0, seed 42)")
        case = prepare(root, "irregular", "rm3/irregular_waves", 1.0)
        edit(next(case.glob("*.hydro.yaml")), "    seed: 42\n", "")
        run_case(exe, case)
        check_config(results(case), "irregular", "input")
        w = waves(results(case))
        check(w.get("Hs") == 2.0 and w.get("Tp") == 8.0, f"irregular: Hs = 2.0, Tp = 8.0 ({w})")
        check(w.get("seed") == 42.0 and w.get("seed_source") == "default", "irregular: seed 42 from the default")

        print("Spectral partitions (shipped seed 42)")
        case = prepare(root, "partitions", "5sa/bimodal", 1.0)
        run_case(exe, case)
        w = waves(results(case))
        check(str(w.get("Hs_status", "")).startswith("not_applicable") and "Hs" not in w,
              "partitions: Hs not applicable, no value")
        check(w.get("seed") == 42.0 and w.get("seed_source") == "input", "partitions: seed 42 from the input")

        print("Imported elevation")
        case = prepare(root, "eta", "rm3/mooring", 1.0)
        run_case(exe, case)
        w = waves(results(case))
        check(all(str(w.get(k, "")).startswith("not_applicable") for k in ("Hs_status", "Tp_status", "seed_status")),
              "eta import: Hs, Tp and seed not applicable")
        check(not any(k in w for k in ("Hs", "Tp", "seed")), "eta import: no numeric Hs, Tp or seed")

        print("Regular type with an eta file (the record defines the sea)")
        case = prepare(root, "regular_eta", "rm3/regular_waves", 1.0)
        shutil.copy(_DEMOS / "rm3" / "mooring" / "eta_rm3_mooring.txt", case / "eta_rm3_mooring.txt")
        edit(next(case.glob("*.hydro.yaml")), "    direction: 0\n",
             "    direction: 0\n    eta_file: eta_rm3_mooring.txt\n    depth: 50.0\n")
        run_case(exe, case)
        w = waves(results(case))
        check(str(w.get("H_status", "")).startswith("not_applicable") and "H" not in w,
              f"regular + eta_file: H not applicable ({w})")

        print("UTF-16 simulation YAML")
        case = prepare(root, "utf16", "rm3/regular_waves", 1.0)
        sim = next(case.glob("*.simulation.yaml"))
        sim.write_bytes(sim.read_text(encoding="utf-8").encode("utf-16"))
        run_case(exe, case)
        a = check_config(results(case), "utf16", "input")
        check(a.get("simulation_yaml.status", "").startswith("not_embedded") and "simulation_yaml.sha256" not in a,
              "UTF-16 simulation YAML: not stored, no digest")

        print("Campaign cell (template Hs 3.0, Tp 10.0; cell Hs 1.5, Tp 8)")
        case = prepare(root, "campaign", "5sa/spreading", 1.0)
        campaign = case.parent / "one_cell.yaml"
        campaign.write_text("kind: performance_matrix\ncase: spreading/\naxes:\n  hs: [1.5]\n  tp: [8]\n"
                            "output:\n  per_cell_h5: true\n", encoding="utf-8")
        run_case(exe, case, ["--campaign", str(campaign)], cwd=case.parent)
        cell = next(p for p in (case.parent / "power_matrix_output").glob("Hs=1.5_Tp=8_*") if p.is_dir())
        h5 = next(cell.glob("*.h5"))
        check_config(h5, "campaign cell", "template")
        w = waves(h5)
        check(w.get("Hs") == 1.5 and w.get("Tp") == 8.0, f"campaign cell: Hs = 1.5, Tp = 8 from the cell ({w})")

    if failures:
        print(f"\nFAILED: {len(failures)} check(s)")
        return 1
    print("\nAll provenance checks passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
