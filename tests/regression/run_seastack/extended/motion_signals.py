"""The extended demo cases of run_tests.py and the body motions compared in each."""
from pathlib import Path

import h5py
import numpy as np

_ALL = ("surge", "sway", "heave", "roll", "pitch", "yaw")

# Case -> body -> degrees of freedom compared. Only motions that the waves
# drive are listed: a degree of freedom that stays near zero (sway, roll and
# yaw in a head sea) holds rounding noise, and its relative error means nothing.
CASE_SIGNALS = {
	# Five hinged bodies in short-crested seas, moored: every degree of freedom responds.
	"5sa/spreading": {f"body{i}": _ALL for i in range(1, 6)},
	"5sa/bimodal": {f"body{i}": _ALL for i in range(1, 6)},
	# Single free-floating hull: every degree of freedom responds in both cases.
	"wigley/spreading": {"body1": _ALL},
	"wigley/damping": {"body1": _ALL},
	# Centre hull (body1) and the two floats (body2, body3), which also roll on their arms.
	"trimaran/rigid": {"body1": ("surge", "heave", "pitch"), "body2": ("heave", "roll"), "body3": ("heave", "roll")},
	# Float (body1) and spar-plate (body2).
	"rm3/regular_waves": {"body1": ("surge", "heave", "pitch"), "body2": ("heave",)},
	"rm3/regular_waves_cc": {"body1": ("surge", "heave", "pitch"), "body2": ("heave",)},
	# Flap (body1) on a fixed base.
	"oswec/native_pto": {"body1": ("surge", "pitch")},
}

# Cases whose results on one platform differ from the references by more than
# the limit, for a reason that is known and being followed up. On that platform
# (a value of sys.platform) the case is still run and its errors are printed,
# but they do not decide the result. Remove an entry once the difference is
# resolved; do not widen the limit or rewrite the reference instead.
KNOWN_PLATFORM_DIFFERENCES = {
	"darwin": {
		"5sa/spreading": "on macOS (arm64) the surge of the moored 5SA differs from Windows and Linux "
			"by 0.6 % over the 600 s run; the cases without mooring agree to 2e-7",
		"5sa/bimodal": "on macOS (arm64) the surge of the moored 5SA differs from Windows and Linux "
			"by 1 % over the 600 s run; the cases without mooring agree to 2e-7",
	},
}

# Signal suffix -> (dataset under /results/model/bodies/<body>/, column, label, displacement).
# A translation is compared as displacement from its first sample: the RMS
# relative error divides by the RMS of the reference, and the mean position of
# a body (up to 160 m along the 5SA) would otherwise hide a change in its motion.
DEGREES_OF_FREEDOM = {
	"surge": ("position", 0, "Surge displacement (m)", True),
	"sway": ("position", 1, "Sway displacement (m)", True),
	"heave": ("position", 2, "Heave displacement (m)", True),
	"roll": ("orientation_xyz", 0, "Roll (rad)", False),
	"pitch": ("orientation_xyz", 1, "Pitch (rad)", False),
	"yaw": ("orientation_xyz", 2, "Yaw (rad)", False),
}


def body_motions(h5_path: Path, selection: dict) -> dict:
	"""Signals name -> (time, values, label) for `selection`, body -> degrees of freedom.

	The signal of body "body2" in "pitch" is named "body2_pitch". A missing
	body, dataset or column is an error; no other quantity is substituted.
	"""
	signals = {}
	with h5py.File(h5_path, "r") as f:
		time = np.asarray(f["/results/time/time"][:], dtype=float).reshape(-1)
		for body, names in selection.items():
			for name in names:
				dataset, column, label, displacement = DEGREES_OF_FREEDOM[name]
				key = f"/results/model/bodies/{body}/{dataset}"
				if key not in f:
					raise KeyError(f"{key} not found in {h5_path}")
				values = np.asarray(f[key][:], dtype=float)
				if values.ndim != 2 or values.shape[1] <= column:
					raise KeyError(f"{key} has shape {values.shape}; column {column} ({name}) not found")
				values = values[:, column]
				if displacement:
					values = values - values[0]
				signals[f"{body}_{name}"] = (time, values, label)
	return signals
