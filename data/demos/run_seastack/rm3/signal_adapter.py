"""Signal adapter for RM3 demo cases (decay and mooring)."""
from pathlib import Path
import numpy as np
import h5py


def _read_time(f):
	for key in ["/results/time/time", "/results/time", "/time"]:
		if key in f:
			return np.asarray(f[key][:], dtype=float).reshape(-1)
	raise KeyError("time vector not found")


def _body_dof(f, name_candidates, col, label):
	"""Read a single DOF column from body position data."""
	for name in name_candidates:
		for key in [
			f"/results/model/bodies/{name}/position",
			f"/results/bodies/{name}/position",
		]:
			if key in f:
				arr = np.asarray(f[key][:])
				if arr.ndim == 2 and arr.shape[1] > col:
					return arr[:, col]
				if arr.ndim == 1 and col == 0:
					return arr
	raise KeyError(f"RM3: DOF col {col} ({label}) not found for: {name_candidates}")


def _is_mooring_case(h5_path: Path) -> bool:
	return "mooring" in h5_path.parts


def _line_max_tension(f, line):
	"""Largest segment tension of a MoorDyn line at each output step [N].

	Read from the results file itself, so the reference value comes from the
	reference file. (MoorDyn's own lines_rm3.out is rewritten by every run, so
	it cannot serve as a reference.) Line 4 joins a buoy to the float's fairlead;
	its maximum is close to, but not the same quantity as, FairTen4.
	"""
	key = f"/results/mooring/line_{line}/line_max_tension"
	if key not in f:
		raise KeyError(f"RM3 mooring: {key} not found")
	return np.asarray(f[key][:], dtype=float).reshape(-1)


def select_signal(h5_path: Path):
	with h5py.File(h5_path, "r") as f:
		t = _read_time(f)
		if _is_mooring_case(h5_path):
			return t, _body_dof(f, ["body1", "float"], 0, "Surge"), "Surge (m)"
		return t, _body_dof(f, ["body2", "plate", "body1", "float"], 2, "Heave"), "Heave (m)"


def select_signals(h5_path: Path):
	with h5py.File(h5_path, "r") as f:
		t = _read_time(f)

		if _is_mooring_case(h5_path):
			return {
				"float_surge": (t, _body_dof(f, ["body1", "float"], 0, "Surge"), "Surge (m)"),
				"line4_max_tension": (t, _line_max_tension(f, 4), "Line 4 maximum tension (N)"),
			}

		return {
			"float": (t, _body_dof(f, ["body1", "float"], 2, "Heave"), "Heave (m)"),
			"plate": (t, _body_dof(f, ["body2", "plate"], 2, "Heave"), "Heave (m)"),
		}


