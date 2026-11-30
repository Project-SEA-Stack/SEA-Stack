#!/usr/bin/env python3
import argparse
import subprocess
import sys
from pathlib import Path

if sys.version_info < (3, 10):
    print("run_tests.py requires Python 3.10 or newer.", file=sys.stderr)
    sys.exit(1)
import importlib.util
import shutil
import numpy as np
import os

# Resolve project root and demos directory for both layouts:
# - Installed: tests/run_tests.py          => ROOT = parents[1], DEMOS = ROOT/demos
# - Source:    tests/regression/run_seastack/run_tests.py => ROOT = parents[3], DEMOS = ROOT/data/demos/run_seastack
_here = Path(__file__).resolve()
_in_source_tree = _here.parents[1].name == "regression"
if _in_source_tree:
    ROOT = _here.parents[3]
    _DEFAULT_DEMOS = ROOT / "data" / "demos" / "run_seastack"
else:
    ROOT = _here.parents[1]
    _DEFAULT_DEMOS = ROOT / "demos"
THIS = _here.parent
DEMOS_DIR = _DEFAULT_DEMOS


def _resolve_compare_template_dir() -> Path | None:
    """Locate a directory containing compare_template.py across source/install layouts.

    Search order (first match wins):
    - tests/regression (source tree layout)
    - tests/regression/utilities (alternative location)
    - siblings relative to installed layout: tests/regression, tests/regression/utilities
    - walk up a few parents and probe known subpaths
    """
    candidates: list[Path] = []
    # Prefer directory containing this script (flat packaged tests/ or run_seastack/)
    candidates.append(THIS)
    candidates.append(THIS.parent)                               # tests/
    candidates.append(THIS.parent / "regression")               # tests/regression (source layout)
    candidates.append(THIS.parent / "regression" / "utilities")
    # Root-based candidates
    candidates.append(ROOT / "tests" / "regression")
    candidates.append(ROOT / "tests" / "regression" / "utilities")

    # Walk up a few levels and try common subpaths
    cur = _here
    for _ in range(6):
        cur = cur.parent
        candidates.append(cur / "tests" / "regression")
        candidates.append(cur / "tests" / "regression" / "utilities")

    for c in candidates:
        try:
            if (c / "compare_template.py").exists():
                return c
        except Exception:
            pass
    return None


def default_exe() -> str:
	"""Best-effort discovery of run_seastack in build and install layouts."""
	# Allow override via environment
	for key in ["SS_RUN_EXE", "RUN_SEASTACK_EXE", "SEASTACK_EXE"]:
		env = os.environ.get(key)
		if env and Path(env).exists():
			return env
	# Typical names: Windows uses run_seastack.exe; Unix uses run_seastack.
	names = ("run_seastack.exe", "run_seastack") if os.name == "nt" else ("run_seastack", "run_seastack.exe")
	# Check typical locations: build tree (Release/Debug), install tree (bin), root
	for name in names:
		for p in [
			ROOT / "build" / "bin" / "Release" / name,
			ROOT / "build" / "bin" / "Debug" / name,
			ROOT / "bin" / name,
			ROOT / name,
		]:
			if p.exists():
				return str(p)
	# Fall back to name; rely on PATH (e.g., RUN-TESTS prepends install/bin)
	return "run_seastack.exe" if os.name == "nt" else "run_seastack"


def _add_utility_paths() -> None:
	"""comparison_verdict and sampled_history: tests/utilities in the package; tests/utilities and
	tests/regression/utilities in the source tree."""
	for cand in (THIS / "utilities", THIS.parents[1] / "utilities", THIS.parent / "utilities"):
		if cand.is_dir() and str(cand) not in sys.path:
			sys.path.insert(0, str(cand))


_add_utility_paths()
from comparison_verdict import ComparisonInputError, Verdict, history  # noqa: E402
from sampled_history import validate_same_times  # noqa: E402


def find_ref(model: str, test_type: str) -> Path:
	"""The case's reference results file: expected/baseline.h5, or the only *.h5 in expected/."""
	expected_dir = DEMOS_DIR / model / test_type / "expected"
	baseline = expected_dir / "baseline.h5"
	if baseline.is_file():
		return baseline
	candidates = sorted(expected_dir.glob("*.h5")) if expected_dir.is_dir() else []
	if len(candidates) == 1:
		return candidates[0]
	if not candidates:
		raise ComparisonInputError(f"no reference results file under {expected_dir}; a run is not compared with itself")
	raise ComparisonInputError(f"several reference files under {expected_dir} "
		f"({', '.join(c.name for c in candidates)}); name the reference baseline.h5")


def _single_output_h5(model: str, test_type: str) -> Path:
	"""The one results.*.h5 that this run wrote (outputs/ is cleared before the run)."""
	outputs = sorted((DEMOS_DIR / model / test_type / "outputs").glob("results.*.h5"))
	if len(outputs) != 1:
		raise ComparisonInputError(f"expected one results.*.h5 under outputs/ after the run, found {len(outputs)}")
	return outputs[0]


def _load_adapter(model: str):
	adapter_path = DEMOS_DIR / model / "signal_adapter.py"
	if not adapter_path.is_file():
		raise ComparisonInputError(f"no signal adapter {adapter_path}")
	spec = importlib.util.spec_from_file_location(f"adapter_{model}", str(adapter_path))
	assert spec and spec.loader
	adapter = importlib.util.module_from_spec(spec)
	spec.loader.exec_module(adapter)  # type: ignore
	return adapter


def _signals(adapter, h5_path: Path) -> dict:
	"""Signals of one results file: name -> (time, values, label)."""
	multi = getattr(adapter, "select_signals", None)
	if multi is not None:
		return dict(multi(h5_path))
	single = getattr(adapter, "select_signal", None)
	if single is not None:
		return {"signal": single(h5_path)}
	raise ComparisonInputError("the signal adapter defines neither select_signals nor select_signal")


# The RMS relative error rule lives in rms_metric.py (installed beside this script).
sys.path.insert(0, str(Path(__file__).resolve().parent))
from rms_metric import DEFAULT_TOLERANCE, rms_relative_error  # noqa: E402


def compare_signals(verdict, sim_signals: dict, ref_signals: dict, tol: float) -> list:
	"""Deterministic regression of a run's signals against the reference's.

	Both are name -> (time, values, label). The run must have at least one
	signal, the same signal names and labels as the reference, and for each
	signal the reference's samples at the same times (no interpolation), with
	finite values. Each RMS relative error is a required comparison against
	`tol`. Records every result in `verdict`; returns (name, t, y_ref, y_sim,
	label) for the signals compared.
	"""
	if not sim_signals:
		raise ComparisonInputError("the signal adapter returned no signals")
	missing = sorted(set(sim_signals) - set(ref_signals))
	extra = sorted(set(ref_signals) - set(sim_signals))
	if missing:
		verdict.fail(f"reference has no {', '.join(missing)} signal(s)")
	if extra:
		verdict.fail(f"run has no {', '.join(extra)} signal(s) that the reference has")
	compared = []
	for name in sorted(set(sim_signals) & set(ref_signals)):
		t_sim, y_sim, y_label = sim_signals[name]
		t_ref, y_ref, ref_label = ref_signals[name]
		if y_label != ref_label:
			verdict.fail(f"{name}: the reference holds {ref_label!r}, the run {y_label!r}")
			continue
		try:
			t_sim, y_sim = history(t_sim, y_sim, f"{name} (run)")
			t_ref, y_ref = history(t_ref, y_ref, f"{name} (reference)")
			validate_same_times(t_ref, t_sim)
			if t_ref.size < 2:
				raise ValueError(f"{t_ref.size} sample(s); a history needs at least two")
		except ValueError as error:
			verdict.fail(f"{name}: {error}")
			continue
		rms_rel = rms_relative_error(y_ref, y_sim)
		ok = verdict.compare(f"{name} RMSrel", rms_rel, max_value=tol)
		print(f"{'PASS' if ok else 'FAIL'} | {name} | N={len(t_sim)} | RMSrel={rms_rel:.3e} | tol={tol:g}")
		compared.append((name, t_sim, y_ref, y_sim, y_label))
	return compared


def run_case(exe: str, model: str, test_type: str, tol: float, update_baseline: bool, quiet: bool, show: bool, gui: bool) -> int:
	"""Run a single case: simulate from cleared outputs, decide the verdict, then plot. Returns 0 or 1.

	The comparison is deterministic regression: each signal of the run must have
	the reference's samples at the same times (no interpolation), the run and the
	reference must have the same signals with the same labels, and every history
	and metric must be finite. A missing setup, run, reference, adapter or signal
	is FAIL, never a skip.
	"""
	case = f"{model}/{test_type}"
	case_dir = DEMOS_DIR / model / test_type
	outputs_dir = case_dir / "outputs"
	verdict = Verdict(case, outputs_dir / "comparison.status.json")
	inputs_setup = case_dir / f"{model}_{test_type}.setup.yaml"
	if not inputs_setup.is_file():
		print(f"FAIL | {case} | missing setup {inputs_setup}", file=sys.stderr)
		verdict.fail(f"missing setup {inputs_setup}")
		return verdict.finish()
	# 1) simulate, from cleared outputs
	shutil.rmtree(outputs_dir, ignore_errors=True)
	if outputs_dir.exists():
		print(f"FAIL | {case} | could not clear {outputs_dir}", file=sys.stderr)
		verdict.fail(f"could not clear {outputs_dir}; a stale results file could be read as this run's")
		return verdict.finish()
	cmd = [sys.executable, str(THIS / "run_simulation.py"), "--exe", exe, "--setup", str(inputs_setup)]
	if not gui:
		cmd.append("--nogui")
	r1 = subprocess.run(cmd, capture_output=quiet, text=True, encoding="utf-8", errors="ignore")
	if r1.returncode != 0:
		if quiet:
			print(r1.stdout, end="")
			print(r1.stderr, end="")
		print(f"FAIL | {case} | simulation exited {r1.returncode}", file=sys.stderr)
		verdict.fail(f"simulation exited {r1.returncode}")
		return verdict.finish()
	# 2) compare
	plots = []
	try:
		outputs_h5 = _single_output_h5(model, test_type)
		if update_baseline:
			dest = case_dir / "expected" / "baseline.h5"
			dest.parent.mkdir(parents=True, exist_ok=True)
			shutil.copy2(outputs_h5, dest)
			print(f"BASELINE | {case} | wrote {dest}", file=sys.stderr)
			# The run becomes the reference; comparing it with itself would prove nothing.
			baseline = Verdict(case, outputs_dir / "comparison.status.json", informational=True)
			baseline.note(f"baseline written to {dest}; not compared")
			return baseline.finish()
		ref = find_ref(model, test_type)
		adapter = _load_adapter(model)
		sim_signals = _signals(adapter, outputs_h5)
		ref_signals = _signals(adapter, ref)
		for name, t, y_ref, y_sim, y_label in compare_signals(verdict, sim_signals, ref_signals, tol):
			plots.append((name, t, y_ref, y_sim, y_label, ref, outputs_h5))
	except (ComparisonInputError, ValueError, KeyError, OSError) as error:
		print(f"FAIL | {case} | {error}", file=sys.stderr)
		verdict.fail(str(error))
	code = verdict.finish()
	# 3) plots, after the verdict is recorded
	if plots:
		try:
			regression_dir = _resolve_compare_template_dir()
			if regression_dir is not None and str(regression_dir) not in sys.path:
				sys.path.insert(0, str(regression_dir))
			from compare_template import create_comparison_plot  # type: ignore
			for name, t, y_ref, y_sim, y_label, ref, outputs_h5 in plots:
				create_comparison_plot(np.column_stack((t, y_ref)), np.column_stack((t, y_sim)),
					f"{model}_{test_type}_test - {name}", str(outputs_dir / "plots"),
					ref_file_path=str(ref), test_file_path=str(outputs_h5), executable_path=None,
					y_label=y_label, executable_patterns=None)
		except (Exception, SystemExit) as error:
			print(f"WARN | {case} | plots not drawn ({error}); the verdict above stands", file=sys.stderr)
	return code


def main() -> int:
	"""CLI entrypoint for running SEA-Stack YAML tests."""
	parser = argparse.ArgumentParser(description="SEA-Stack – test runner")
	parser.add_argument("--exe", default=default_exe(), help="Path to run_seastack.exe")
	parser.add_argument("--demos-dir", type=str, default=None, help="Path to demos directory (auto-detected if omitted)")
	parser.add_argument("--tol", type=float, default=DEFAULT_TOLERANCE,
		help=f"RMS relative error tolerance (default {DEFAULT_TOLERANCE:g})")
	parser.add_argument("--update-baseline", action="store_true", help="Overwrite reference with current simulation output")
	parser.add_argument("--quiet", action="store_true", help="Suppress subprocess logs (summary only)")
	parser.add_argument("--show", action="store_true", help="Display plots interactively (in addition to saving)")
	parser.add_argument("--gui", action="store_true", help="Run simulations with GUI (omit --nogui)")
	# selectors
	parser.add_argument("--all", action="store_true", help="Run all known tests")
	parser.add_argument("--all-tests", dest="all", action="store_true", help="Alias for --all")
	parser.add_argument("--all_tests", dest="all", action="store_true", help="Alias for --all")
	parser.add_argument("--sphere-decay", action="store_true", help="Run IEA sphere decay")
	parser.add_argument("--sphere-decay-ss", action="store_true", help="Run IEA sphere decay (state-space)")
	parser.add_argument("--sphere-irregular-ss", action="store_true", help="Run IEA sphere irregular waves (state-space)")
	parser.add_argument("--oswec-decay", action="store_true", help="Run OSWEC still-water decay (minimal)")
	parser.add_argument("--oswec-regular", action="store_true", help="Run OSWEC regular waves")
	parser.add_argument("--oswec-irregular", action="store_true", help="Run OSWEC irregular waves")
	parser.add_argument("--rm3-decay", action="store_true", help="Run RM3 still-water decay (minimal)")
	parser.add_argument("--rm3-regular", action="store_true", help="Run RM3 regular waves")
	parser.add_argument("--rm3-irregular", action="store_true", help="Run RM3 irregular waves")
	parser.add_argument("--rm3-mooring", action="store_true", help="Run RM3 mooring (MoorDyn)")
	parser.add_argument(
		"--f3of-decay-c1",
		action="store_true",
		help="Run F3OF decay_dt1 (verification Decay C1 surge); omitted from release ZIP",
	)
	parser.add_argument(
		"--f3of-decay-c2",
		action="store_true",
		help="Run F3OF decay_dt2 (verification Decay C2 pitch); omitted from release ZIP",
	)
	parser.add_argument(
		"--f3of-decay-c3",
		action="store_true",
		help="Run F3OF decay_dt3 (verification Decay C3 flap pitch); alias of --f3of-decay-dt3",
	)
	parser.add_argument(
		"--f3of-decay-dt3",
		action="store_true",
		help="Run F3OF decay_dt3 (ships in release ZIP)",
	)
	parser.add_argument("--sphere-decay-nl-1m", action="store_true", help="Run IEA sphere decay, nonlinear hydrostatics, 1 m drop")
	parser.add_argument("--sphere-decay-nl-5m", action="store_true", help="Run IEA sphere decay, nonlinear hydrostatics, 5 m drop")
	parser.add_argument("--sphere-decay-lin-5m", action="store_true", help="Run IEA sphere decay, linear hydrostatics, 5 m drop")
	parser.add_argument("--rm3-decay-nl", action="store_true", help="Run RM3 decay, nonlinear hydrostatics (float only)")
	parser.add_argument("--sphere-regular-nl", action="store_true", help="Run IEA sphere regular waves, nonlinear hydrostatics")
	parser.add_argument("--sphere-regular-lin", action="store_true", help="Run IEA sphere regular waves H = 6 m with optimum PTO, linear hydrostatics (twin of --sphere-regular-nlfk)")
	parser.add_argument("--sphere-regular-nlfk", action="store_true", help="Run IEA sphere regular waves H = 6 m with optimum PTO, nonlinear Froude-Krylov")
	args = parser.parse_args()

	global DEMOS_DIR
	if args.demos_dir:
		DEMOS_DIR = Path(args.demos_dir).resolve()
	elif os.environ.get("SS_DEMOS_DIR"):
		DEMOS_DIR = Path(os.environ["SS_DEMOS_DIR"]).resolve()

	selections: list[tuple[str,str]] = []
	if args.all:
		selections.extend([
			("iea_sphere", "decay"),
			("iea_sphere", "decay_ss"),
			("iea_sphere", "irregular_waves_ss"),
			("iea_sphere", "decay_nl_1m"),
			("iea_sphere", "decay_nl_5m"),
			("iea_sphere", "decay_lin_5m"),
			("iea_sphere", "regular_waves_nl"),
			("iea_sphere", "regular_waves_lin"),
			("iea_sphere", "regular_waves_nlfk"),
			("oswec", "regular_waves"),
			("oswec", "irregular_waves"),
			("rm3", "irregular_waves"),
			("rm3", "mooring"),
			("rm3", "decay_nl"),
			("f3of", "decay_dt3"),
		])
	else:
		if args.sphere_decay:
			selections.append(("iea_sphere", "decay"))
		if args.sphere_decay_ss:
			selections.append(("iea_sphere", "decay_ss"))
		if args.sphere_irregular_ss:
			selections.append(("iea_sphere", "irregular_waves_ss"))
		if args.oswec_decay:
			selections.append(("oswec", "decay"))
		if args.oswec_regular:
			selections.append(("oswec", "regular_waves"))
		if args.oswec_irregular:
			selections.append(("oswec", "irregular_waves"))
		if args.rm3_decay:
			selections.append(("rm3", "decay"))
		if args.rm3_regular:
			selections.append(("rm3", "regular_waves"))
		if args.rm3_irregular:
			selections.append(("rm3", "irregular_waves"))
		if args.rm3_mooring:
			selections.append(("rm3", "mooring"))
		if args.f3of_decay_c1:
			selections.append(("f3of", "decay_dt1"))
		if args.f3of_decay_c2:
			selections.append(("f3of", "decay_dt2"))
		if args.f3of_decay_c3 or args.f3of_decay_dt3:
			selections.append(("f3of", "decay_dt3"))
		if args.sphere_decay_nl_1m:
			selections.append(("iea_sphere", "decay_nl_1m"))
		if args.sphere_decay_nl_5m:
			selections.append(("iea_sphere", "decay_nl_5m"))
		if args.sphere_decay_lin_5m:
			selections.append(("iea_sphere", "decay_lin_5m"))
		if args.rm3_decay_nl:
			selections.append(("rm3", "decay_nl"))
		if args.sphere_regular_nl:
			selections.append(("iea_sphere", "regular_waves_nl"))
		if args.sphere_regular_lin:
			selections.append(("iea_sphere", "regular_waves_lin"))
		if args.sphere_regular_nlfk:
			selections.append(("iea_sphere", "regular_waves_nlfk"))
		if not selections:
			print(
				"No tests selected. Use --all or flags such as "
				"--sphere-decay/--sphere-decay-ss/--sphere-irregular-ss/--sphere-decay-nl-1m/--sphere-decay-nl-5m/--sphere-decay-lin-5m "
				"--sphere-regular-nl/--sphere-regular-lin/--sphere-regular-nlfk "
				"--oswec-regular/--oswec-irregular/--oswec-decay "
				"--rm3-regular/--rm3-irregular/--rm3-mooring/--rm3-decay/--rm3-decay-nl "
				"--f3of-decay-c1/--f3of-decay-c2/--f3of-decay-c3/--f3of-decay-dt3",
				file=sys.stderr,
			)
			return 2

	failed = []
	for model, test_type in selections:
		if run_case(args.exe, model, test_type, args.tol, args.update_baseline, args.quiet, args.show, args.gui) != 0:
			failed.append(f"{model}/{test_type}")
	done = len(selections) - len(failed)
	if args.update_baseline:
		# Baselines written are not comparisons; they are not counted as passed.
		print(f"{done} of {len(selections)} baseline(s) written, not compared" +
			(f"; failed: {', '.join(failed)}" if failed else ""))
	else:
		print(f"{done} of {len(selections)} case(s) passed" +
			(f"; failed: {', '.join(failed)}" if failed else ""))
	return 1 if failed else 0


if __name__ == "__main__":
	raise SystemExit(main())