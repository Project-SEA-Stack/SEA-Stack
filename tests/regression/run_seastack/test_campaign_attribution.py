#!/usr/bin/env python3
"""
Campaign configuration and attribution (performance_matrix), on 0.2 s copies of
the RM3 demo cases.

  1. Setup: an explicit case.setup wins over a discoverable model.setup.yaml;
     a case.setup that does not exist stops the campaign; every cell, serial
     and parallel, embeds the setup text with its SHA-256.
  2. Identity: cells are named in the readable form (axis values 0.1 and 2.3
     give Hs=0.1 and Hs=2.3) and identified by axis position; two cells whose
     names would coincide, a repeated axis value, or an axis in an unrecognised
     form stop the campaign; a result reporting another position is rejected.
  3. Labels: a seed axis needs a sea with random phases and integer seeds of
     1 or more; a template seed of 0 is labelled with the seed simulated (42);
     /inputs/simulation/waves records the seed and direction simulated.
  4. Completeness: a filtered campaign is matrix complete with excluded cells;
     a failed cell in the scatter table makes it incomplete with no AEP, one
     outside the table leaves the AEP available; the AEP is the weighted sum
     when every positive scatter row has one ok cell; a rerun leaves no results
     of an earlier run in a cell directory; an interrupted summary write leaves
     no file that claims completeness.

The checks use two test-only environment variables of run_seastack:
SEASTACK_TEST_WRONG_CELL_INDEX (a campaign cell reports another position) and
SEASTACK_TEST_INTERRUPT_SUMMARY (the summary write stops before its marker).

Needs h5py (exit code 77, skipped, if missing). Usage:
    python test_campaign_attribution.py --exe <path/to/run_seastack>
"""

from __future__ import annotations

import argparse
import hashlib
import os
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

END_TIME = 0.2  # [s]
failures: list[str] = []


def check(ok: bool, what: str) -> None:
    print(f"  {'PASS' if ok else 'FAIL'}: {what}")
    if not ok:
        failures.append(what)


def text(value) -> str:
    return value.decode() if isinstance(value, bytes) else str(value)


def campaign(exe: str, platform: Path, name: str, body: str, env_extra: dict | None = None) -> tuple[int, str, Path]:
    """Write <name>.yaml beside the case folders and run it; return (exit code, output, output directory)."""
    path = platform / f"{name}.yaml"
    out = platform / f"out_{name}"
    path.write_text(f"kind: performance_matrix\n{body}output:\n  directory: out_{name}\n  per_cell_h5: true\n",
                    encoding="utf-8")
    env = _run_env()
    env.update(env_extra or {})
    proc = subprocess.run([exe, "--nogui", "--quiet", "--campaign", str(path)], capture_output=True, text=True,
                          encoding="utf-8", errors="replace", env=env, timeout=1800, cwd=platform)
    return proc.returncode, proc.stdout + proc.stderr, out


def summary(out: Path) -> h5py.File:
    return h5py.File(out / "power_matrix_summary.h5", "r")


def cell_results(out: Path) -> dict[str, Path]:
    return {d.name: next(d.glob("results.*.h5")) for d in sorted(out.iterdir())
            if d.is_dir() and not d.name.startswith(".") and any(d.glob("results.*.h5"))}


def waves(h5: Path) -> dict:
    with h5py.File(h5, "r") as f:
        return {k: (text(v) if isinstance(v, (bytes, str)) else v) for k, v in f["inputs/simulation/waves"].attrs.items()}


def setup_embedded(h5: Path, source: Path) -> bool:
    with h5py.File(h5, "r") as f:
        cfg = f["meta/config"]
        if "setup_yaml" not in cfg:
            return False
        data = cfg["setup_yaml"][()]
        data = data if isinstance(data, bytes) else str(data).encode("utf-8")
        return (data == source.read_bytes() and hashlib.sha256(data).hexdigest() == text(cfg.attrs["sha256"])
                and Path(text(cfg.attrs["source_path"])).resolve() == source.resolve())


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument("--exe", required=True)
    exe = str(Path(ap.parse_args().exe).resolve())
    with tempfile.TemporaryDirectory(prefix="seastack_campaign_") as tmp:
        root = Path(tmp)
        irregular = prepare(root, "c", "rm3/irregular_waves", END_TIME)
        platform = irregular.parent
        regular = prepare(root, "r", "rm3/regular_waves", END_TIME)
        setup = irregular / "rm3_irregular_waves.setup.yaml"
        one_cell = "axes:\n  hs: [1.0]\n  tp: [8]\n"

        print("1. Effective setup")
        # A decoy that discovery would pick first (model.setup.yaml) names
        # another simulation file.
        sim = irregular / "rm3_irregular_waves.simulation.yaml"
        (irregular / "decoy.simulation.yaml").write_text(sim.read_text(encoding="utf-8"), encoding="utf-8")
        decoy = irregular / "model.setup.yaml"
        decoy.write_text(setup.read_text(encoding="utf-8").replace(sim.name, "decoy.simulation.yaml"),
                         encoding="utf-8")
        code, log, out = campaign(exe, platform, "explicit_setup",
                                  f"case:\n  directory: irregular_waves/\n  setup: {setup.name}\n" + one_cell)
        check(code == 0, f"explicit case.setup: exit 0 (exit {code})")
        if code == 0:
            with summary(out) as f:
                meta = {k: text(v) for k, v in f["meta"].attrs.items() if isinstance(v, (bytes, str))}
            check(meta.get("setup_source") == "case.setup" and Path(meta.get("setup_file", "")).name == setup.name,
                  f"summary records the explicit setup ({meta.get('setup_file')}, {meta.get('setup_source')})")
            check(Path(meta.get("simulation_file", "")).name == sim.name,
                  f"the explicit setup's simulation file is used, not the decoy's ({meta.get('simulation_file')})")
            cells = cell_results(out)
            check(len(cells) == 1 and all(setup_embedded(h5, setup) for h5 in cells.values()),
                  "the cell embeds the explicit setup's text and digest")
        code, log, out = campaign(exe, platform, "missing_setup",
                                  "case:\n  directory: irregular_waves/\n  setup: absent.setup.yaml\n" + one_cell)
        check(code != 0 and "case.setup names" in log and not (out / "power_matrix_summary.h5").exists(),
              f"a case.setup that does not exist stops the campaign (exit {code})")
        decoy.unlink()

        for workers in (1, 2):
            code, log, out = campaign(exe, platform, f"provenance_{workers}",
                                      "case: irregular_waves/\naxes:\n  hs: [1.0, 1.5]\n  tp: [8]\n"
                                      f"execution:\n  max_workers: {workers}\n")
            cells = cell_results(out) if code == 0 else {}
            check(code == 0 and len(cells) == 2 and all(setup_embedded(h5, setup) for h5 in cells.values()),
                  f"{'serial' if workers == 1 else 'parallel'} cells embed the discovered setup and its digest "
                  f"(exit {code}, {len(cells)} cells)")

        print("2. Identity and names")
        code, log, out = campaign(exe, platform, "names", "case: irregular_waves/\naxes:\n  hs: [0.1, 2.3]\n  tp: [8]\n")
        names = sorted(cell_results(out)) if code == 0 else []
        check(names == ["Hs=0.1_Tp=8_Dir=0_S=42", "Hs=2.3_Tp=8_Dir=0_S=42"], f"readable cell names ({names})")
        if code == 0:
            with summary(out) as f:
                check("cells/hs_index" in f and list(f["cells/hs_index"][:]) == [0, 1] and
                      list(f["cells/tp_index"][:]) == [0, 0],
                      "summary records each cell's axis position")
        code, log, out = campaign(exe, platform, "collision",
                                  "case: irregular_waves/\naxes:\n  hs: [1.0, 1.0000001]\n  tp: [8]\n")
        check(code != 0 and "would share the directory name" in log and not out.joinpath("Hs=1_Tp=8_Dir=0_S=42").exists(),
              f"values that print alike stop the campaign before any cell runs (exit {code})")
        code, log, out = campaign(exe, platform, "repeat", "case: irregular_waves/\naxes:\n  hs: [1.0, 1.0]\n  tp: [8]\n")
        check(code != 0, f"a repeated axis value stops the campaign (exit {code})")
        code, log, out = campaign(exe, platform, "axis_form",
                                  "case: irregular_waves/\naxes:\n  hs: [1.0]\n  tp: [8]\n  seed: {values: [5, 6]}\n")
        check(code != 0 and "axes.seed" in log,
              f"an axis in an unrecognised form stops the campaign instead of running the template's value (exit {code})")
        code, log, out = campaign(exe, platform, "axis_linspace_extra",
                                  "case: irregular_waves/\naxes:\n  hs: {linspace: {start: 1, stop: 2, num: 2}, values: [5]}\n"
                                  "  tp: [8]\n")
        check(code != 0 and "axes.hs" in log and "only linspace" in log,
              f"an axis map with a key beside linspace stops the campaign (exit {code})")
        code, log, out = campaign(exe, platform, "axis_linspace_no_num",
                                  "case: irregular_waves/\naxes:\n  hs: {linspace: {start: 1, stop: 2}}\n  tp: [8]\n")
        check(code != 0 and "axes.hs" in log and "start, stop and num" in log,
              f"a linspace without num names what is missing (exit {code})")
        code, log, out = campaign(exe, platform, "axis_linspace_num_zero",
                                  "case: irregular_waves/\naxes:\n  hs: {linspace: {start: 1, stop: 2, num: 0}}\n  tp: [8]\n")
        check(code != 0 and "axes.hs" in log and "at least 1" in log,
              f"a linspace with num 0 stops instead of running one cell (exit {code})")
        (platform / "scatter.csv").write_text("Hs,Tp,probability\n1.0,8,0.5\n1.5,8,0.3\n", encoding="utf-8")
        code, log, out = campaign(exe, platform, "wrong_position",
                                  "case: irregular_waves/\naxes:\n  hs: [1.0, 1.5]\n  tp: [8]\n"
                                  "execution:\n  max_workers: 2\nscatter:\n  file: scatter.csv\n",
                                  {"SEASTACK_TEST_WRONG_CELL_INDEX": "1"})
        check(code == 3, f"results reporting another position: exit 3 ({code})")
        if (out / "power_matrix_summary.h5").exists():
            with summary(out) as f:
                reasons = [text(r) for r in f["cells/skip_reason"][:]]
                meta = dict(f["meta"].attrs)
                check(list(f["cells/status"][:]) == [2, 2] and all("result is for cell" in r for r in reasons),
                      f"each such result is a failed cell ({reasons})")
                check(text(meta.get("matrix_complete")) == "false" and "aep" not in f and
                      text(meta.get("aep_status")) == "unavailable" and "not ok" in text(meta.get("aep_reason")),
                      "a failed cell: matrix incomplete, no AEP, and the reason recorded")
        else:
            check(False, "summary written for a campaign with failed cells")

        print("3. Labels describe the run")
        code, log, out = campaign(exe, regular.parent, "seed_regular",
                                  "case: regular_waves/\naxes:\n  hs: [1.0]\n  tp: [8]\n  seed: [1, 2]\n")
        check(code != 0 and "random phases" in log, f"a seed axis on a regular sea stops the campaign (exit {code})")
        for bad in ("0", "-3", "1.5"):
            code, log, out = campaign(exe, platform, f"seed_bad_{bad.replace('.', 'p').replace('-', 'm')}",
                                      f"case: irregular_waves/\naxes:\n  hs: [1.0]\n  tp: [8]\n  seed: [{bad}]\n")
            check(code != 0, f"seed axis value {bad} stops the campaign (exit {code})")
        code, log, out = campaign(exe, platform, "seeds",
                                  "case: irregular_waves/\naxes:\n  hs: [1.0]\n  tp: [8]\n  heading: [0, 30]\n"
                                  "  seed: [3, 7]\n")
        cells = cell_results(out) if code == 0 else {}
        expected = {f"Hs=1_Tp=8_Dir={d}_S={s}": (float(d), float(s)) for d in (0, 30) for s in (3, 7)}
        check(sorted(cells) == sorted(expected), f"heading and seed axes name the cells ({sorted(cells)})")
        for name, h5 in cells.items():
            w = waves(h5)
            d, s = expected.get(name, (None, None))
            check(w.get("seed") == s and w.get("direction") == d and w.get("direction.units") == "deg",
                  f"{name}: /inputs/simulation/waves seed {w.get('seed')} and direction {w.get('direction')}")
        hydro = irregular / "rm3_irregular_waves.hydro.yaml"
        hydro_text = hydro.read_text(encoding="utf-8")
        hydro.write_text(hydro_text.replace("    seed: 42\n", "    seed: 0\n"), encoding="utf-8")
        code, log, out = campaign(exe, platform, "seed_zero", "case: irregular_waves/\n" + one_cell)
        cells = cell_results(out) if code == 0 else {}
        seeds = [waves(h5).get("seed") for h5 in cells.values()]
        check(list(cells) == ["Hs=1_Tp=8_Dir=0_S=42"] and seeds == [42.0],
              f"template seed 0: labelled with the seed simulated, 42 ({list(cells)}, {seeds})")
        hydro.write_text(hydro_text, encoding="utf-8")

        print("4. Completeness and AEP")
        code, log, out = campaign(exe, platform, "filtered", "case: irregular_waves/\naxes:\n  hs: [0.5, 3.5]\n  tp: [5]\n")
        check(code == 0, f"filtered campaign: exit 0 ({code})")
        if code == 0:
            with summary(out) as f:
                m = f["meta"].attrs
                check(text(m.get("matrix_complete")) == "true" and m.get("cells_excluded") == 1 and
                      m.get("cells_ok") == 1 and m.get("cells_failed") == 0 and
                      text(m.get("file_complete")) == "true" and text(m.get("version")) == "2" and
                      "complete" not in m and list(f["cells/status"][:]) == [0, 1],
                      "filtered campaign: matrix complete, one excluded cell, file complete")
        code, log, out = campaign(exe, platform, "aep", "case: irregular_waves/\naxes:\n  hs: [1.0, 1.5]\n  tp: [8]\n"
                                  "scatter:\n  file: scatter.csv\n")
        if code == 0:
            with summary(out) as f:
                power = f["cells/mean_absorbed_power_W"][:]
                expected_wh = 0.0
                for p, w in zip(power, (0.5, 0.3)):
                    expected_wh += float(p) * w * 8766.0
                m = f["meta"].attrs
                check("aep" in f and f["aep"].attrs["annual_energy_Wh"] == expected_wh and
                      text(m.get("aep_status")) == "complete" and abs(m.get("aep_probability_covered", 0) - 0.8) < 1e-15,
                      f"complete coverage: AEP is the weighted sum ({f['aep'].attrs.get('annual_energy_Wh') if 'aep' in f else None} Wh)")
        else:
            check(False, f"AEP campaign: exit 0 ({code})")
        # A failed cell outside the scatter table: the matrix is incomplete, but
        # every positive row has its ok cell, so the AEP is available.
        (platform / "scatter_one.csv").write_text("Hs,Tp,probability\n1.0,8,0.4\n", encoding="utf-8")
        code, log, out = campaign(exe, platform, "fail_outside", "case: irregular_waves/\naxes:\n  hs: [1.0, 0]\n"
                                  "  tp: [8]\nscatter:\n  file: scatter_one.csv\n")
        if (out / "power_matrix_summary.h5").exists():
            with summary(out) as f:
                m = f["meta"].attrs
                check(code == 3 and list(f["cells/status"][:]) == [0, 2] and text(m.get("matrix_complete")) == "false"
                      and text(m.get("aep_status")) == "complete" and "aep" in f,
                      "a failed cell outside the scatter table: matrix incomplete, AEP still available")
        else:
            check(False, f"failed cell outside the scatter table: summary written (exit {code})")
        # A rerun into the same directory after the template stops working: the
        # failed cell must not keep the earlier run's results file.
        code, log, out = campaign(exe, platform, "rerun", "case: irregular_waves/\n" + one_cell)
        first = sorted(cell_results(out)) if code == 0 else []
        hydro.write_text(hydro_text.replace("    seed: 42\n", "    seed: 42\n    spreading:\n      type: cos2s\n"
                                            "      s: 20\n").replace("      n_omega: 512\n",
                                                                     "      n_omega: 512\n      n_theta: 9\n"),
                         encoding="utf-8")
        code, log, out = campaign(exe, platform, "rerun", "case: irregular_waves/\n" + one_cell)
        hydro.write_text(hydro_text, encoding="utf-8")
        with summary(out) as f:
            failed = list(f["cells/status"][:]) == [2]
        left = list((out / "Hs=1_Tp=8_Dir=0_S=42").glob("results.*.h5")) if (out / "Hs=1_Tp=8_Dir=0_S=42").exists() else []
        check(first == ["Hs=1_Tp=8_Dir=0_S=42"] and code == 3 and failed and not left,
              f"rerun with a failing template: cell failed and no earlier results file left ({left})")
        stale = platform / "out_interrupted"
        stale.mkdir(exist_ok=True)
        if (out / "power_matrix_summary.h5").exists():
            (out / "power_matrix_summary.h5").replace(stale / "power_matrix_summary.h5")
        code, log, out = campaign(exe, platform, "interrupted", "case: irregular_waves/\n" + one_cell,
                                  {"SEASTACK_TEST_INTERRUPT_SUMMARY": "1"})
        claims = False
        target = out / "power_matrix_summary.h5"
        if target.exists():
            try:
                with h5py.File(target, "r") as f:
                    claims = text(f["meta"].attrs.get("file_complete", "")) == "true"
            except OSError:
                claims = False  # unreadable partial file
        check(code != 0 and not claims,
              f"interrupted summary write (exit {code}): no file claims completeness, the earlier summary is gone")

    if failures:
        print(f"\nFAILED: {len(failures)} check(s)")
        return 1
    print("\nAll campaign attribution checks passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
