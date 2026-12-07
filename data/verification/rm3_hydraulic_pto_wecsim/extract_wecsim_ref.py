#!/usr/bin/env python3
"""
Extract the WEC-Sim reference signals of the RM3 hydraulic PTO verification
case into raw/wecsim/.

Reference case: WEC-Sim_Applications PTO-Sim/RM3/RM3_cHydraulic_PTO, run with
WEC-Sim. Two runs are used (see manifest.json for versions, overrides and
dates):

  open loop   the case as shipped: irregular waves, Pierson-Moskowitz,
              Hs 2.5 m, Tp 8 s, phase seed 1, 400 s, step 0.01 s.
  coupled     the same model with the lines
                  waves = waveClass('regularCIC'); waves.height = 2.5;
                  waves.period = 8; simu.b2b = 1; simu.dt = 0.005;
              appended to wecSimInputFile.m.

Each run directory must contain signals.mat: a MATLAB v7.3 (HDF5) file with
one struct, outputStruct, holding the fields of the WEC-Sim `output` object
(ptos, ptoSim, bodies, ...).

Signals extracted (SI units):

  time      ptos.time                                        [s]
  rel_pos   ptos.position, heave: float minus plate, from the
            initial position                                 [m]
  rel_vel   ptos.velocity, heave                             [m/s]
  F_pto     ptoSim(1).forcePTO (hydraulic cylinder block); the
            absorbed power is -F_pto * rel_vel               [N]
  p_hp      ptoSim(3).pressure (high-pressure accumulator)   [Pa]
  p_lp      ptoSim(4).pressure (low-pressure accumulator)    [Pa]
  float_z   bodies(1).position, heave: z of the centre of
            gravity of the float (coupled run only)          [m]

Output (written once; the files in raw/ are not modified afterwards):

  raw/wecsim/open_loop_irregular_dt0p01.csv
      every sample of the open-loop run (40001 rows). The sample-to-sample
      alternation of the WEC-Sim valve flow at this step makes a decimated
      record a biased sample, so none is dropped.
  raw/wecsim/coupled_regular_dt0p005_every5.csv
      every 5th sample of the coupled run (16001 rows, 0.025 s apart).

Values are written with 10 significant digits.

Usage:
    python data/verification/rm3_hydraulic_pto_wecsim/extract_wecsim_ref.py \\
        --open-loop-run DIR --coupled-run DIR [--force]

Needs numpy and h5py.
"""

import argparse
import hashlib
import sys
from pathlib import Path

import numpy as np

try:
    import h5py
except ImportError:
    sys.exit("h5py is required: pip install h5py")

HERE = Path(__file__).resolve().parent
RAW_DIR = HERE / "raw" / "wecsim"

OPEN_LOOP_FILE = "open_loop_irregular_dt0p01.csv"
COUPLED_FILE = "coupled_regular_dt0p005_every5.csv"
COUPLED_STRIDE = 5  # keep every 5th sample of the coupled run

HEAVE = 2  # index of the heave component in the 6-DOF WEC-Sim arrays

# Index (0-based) of each PTO-Sim block in the ptoSim struct array of the case.
PTOSIM_CYLINDER = 0
PTOSIM_HP_ACCUMULATOR = 2
PTOSIM_LP_ACCUMULATOR = 3


def sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def matrix(dataset):
    """A numeric MATLAB array as (rows, columns); HDF5 stores it transposed."""
    values = np.array(dataset[()], dtype=float)
    return values.T if values.ndim == 2 else values


def struct_array_field(mat, group, field, index):
    """Field `field` of element `index` of a MATLAB struct array, as a 1-D array."""
    reference = group[field][()].ravel(order="F")[index]
    return matrix(mat[reference]).ravel()


def load_signals(run_dir, with_float):
    """The signals listed in the module docstring, as a dict of 1-D arrays."""
    path = Path(run_dir) / "signals.mat"
    if not path.is_file():
        sys.exit(f"signals.mat not found in {run_dir}")
    with h5py.File(path, "r") as mat:
        out = mat["outputStruct"]
        ptos, pto_sim = out["ptos"], out["ptoSim"]
        signals = {
            "time": matrix(ptos["time"]).ravel(),
            "rel_pos": matrix(ptos["position"])[:, HEAVE],
            "rel_vel": matrix(ptos["velocity"])[:, HEAVE],
            "F_pto": struct_array_field(mat, pto_sim, "forcePTO", PTOSIM_CYLINDER),
            "p_hp": struct_array_field(mat, pto_sim, "pressure", PTOSIM_HP_ACCUMULATOR),
            "p_lp": struct_array_field(mat, pto_sim, "pressure", PTOSIM_LP_ACCUMULATOR),
        }
        pto_sim_time = struct_array_field(mat, pto_sim, "time", PTOSIM_CYLINDER)
        if with_float:
            float_position = struct_array_field(mat, out["bodies"], "position", 0)
            signals["float_z"] = float_position.reshape(-1, 6)[:, HEAVE]

    n = signals["time"].size
    for name, values in signals.items():
        if values.size != n or not np.isfinite(values).all():
            sys.exit(f"{path}: signal {name} has {values.size} samples (time has {n}) or is not finite")
    if pto_sim_time.size != n or np.abs(pto_sim_time - signals["time"]).max() > 1e-9:
        sys.exit(f"{path}: the PTO-Sim and PTO time bases differ")
    return signals, path


def write_csv(path, columns, signals, stride, comments, force):
    if path.exists() and not force:
        sys.exit(f"{path} exists; the raw files are written once (use --force to replace)")
    path.parent.mkdir(parents=True, exist_ok=True)
    data = np.column_stack([signals[name][::stride] for name in columns])
    with open(path, "w", newline="\n", encoding="utf-8") as stream:
        for line in comments:
            stream.write(f"# {line}\n")
        stream.write("# columns: " + ",".join(columns) + "\n")
        for row in data:
            stream.write(",".join(f"{value:.10g}" for value in row) + "\n")
    print(f"  -> {path}  ({data.shape[0]} rows, {path.stat().st_size} bytes)")


def describe(signals, path):
    time = signals["time"]
    steps = np.diff(time)
    print(f"{path}")
    print(f"  sha256 {sha256(path)}")
    print(f"  {time.size} samples, t = {time[0]:g} .. {time[-1]:g} s, "
          f"step {steps.min():.6g} .. {steps.max():.6g} s")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--open-loop-run", required=True,
                        help="run directory of the case as shipped (contains signals.mat)")
    parser.add_argument("--coupled-run", required=True,
                        help="run directory of the regularCIC, b2b = 1, dt = 0.005 s run (contains signals.mat)")
    parser.add_argument("--force", action="store_true", help="replace existing raw files")
    args = parser.parse_args()

    open_loop, open_loop_path = load_signals(args.open_loop_run, with_float=False)
    describe(open_loop, open_loop_path)
    write_csv(RAW_DIR / OPEN_LOOP_FILE, ["time", "rel_pos", "rel_vel", "F_pto", "p_hp", "p_lp"], open_loop, 1,
              ["WEC-Sim RM3_cHydraulic_PTO as shipped: irregular PM, Hs 2.5 m, Tp 8 s, seed 1, dt 0.01 s",
               f"run {Path(args.open_loop_run).name}, signals.mat sha256 {sha256(open_loop_path)}",
               "every sample; units s, m, m/s, N, Pa, Pa"],
              args.force)

    coupled, coupled_path = load_signals(args.coupled_run, with_float=True)
    describe(coupled, coupled_path)
    if (coupled["time"].size - 1) % COUPLED_STRIDE != 0:
        sys.exit("the coupled record does not end on a kept sample")
    write_csv(RAW_DIR / COUPLED_FILE, ["time", "float_z", "rel_pos", "rel_vel", "F_pto", "p_hp", "p_lp"], coupled,
              COUPLED_STRIDE,
              ["WEC-Sim RM3_cHydraulic_PTO with regularCIC, H 2.5 m, T 8 s, simu.b2b = 1, dt 0.005 s",
               f"run {Path(args.coupled_run).name}, signals.mat sha256 {sha256(coupled_path)}",
               f"every {COUPLED_STRIDE}th sample; units s, m, m, m/s, N, Pa, Pa"],
              args.force)
    print("Done. Run normalize.py to write normalized/wecsim/.")


if __name__ == "__main__":
    main()
